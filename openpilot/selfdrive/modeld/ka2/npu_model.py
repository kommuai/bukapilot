"""capa 1 (KA2): el modelo de manejo de openpilot 1.0 corriendo en el NPU del KA2.

Reemplaza a ModelState de modeld.py (que en comma corre todo en la GPU con tinygrad) con la
misma interfaz: run(bufs, transforms, inputs) -> dict de salidas ya interpretadas.

Como se arma:
  - imagen: rkr_warp_nv12 (C++, CPU) hace la misma perspectiva que compile_warp.py de comma,
    pixel por pixel identica (probado), y deja 6x128x256 por camara.
  - memoria del modelo (cuadros, deseos y rasgos anteriores): la lleva este archivo con anillos,
    igual que las colas que el ONNX de comma tiene adentro (probado: partir_supercombo.py).
  - NPU: vision_fp16.rknn (convoluciones -> mean_1) y politica_fp16.rknn (transformer -> salidas),
    con el Gelu exacto "sigt" (ver argpilot/herramientas/bajar_opset.py --sigt).
"""
import ctypes
import json
import os
from collections.abc import Callable, Mapping
from pathlib import Path

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.parse_model_outputs import Parser

KA2_DIR = Path(__file__).resolve().parent
MODELS_DIR = KA2_DIR.parent / 'models' / 'ka2'
LIB_PATH = KA2_DIR / 'librknn_runner.so'

# nucleos del NPU: el manejo en los nucleos 0+1 (3) y el monitoreo en el 2 (4), asi no se esperan.
# Medido 17-12: el manejo tarda lo mismo en 0+1 que en los tres (16,1 vs 16,8 ms de vision)
CORE_MASK_VISION = int(os.getenv('KA2_NPU_MASK_VISION', '3'))
CORE_MASK_POLICY = int(os.getenv('KA2_NPU_MASK_POLICY', '3'))

IMG_HIST = 5      # cuadros guardados por camara (el modelo usa el mas viejo y el nuevo)
DESIRE_HIST = 132
FEAT_HIST = 128
FEAT_STEP = 4     # la politica ve 1 de cada 4 rasgos (32 de 128)
FEAT_LEN = 512


def _load_lib() -> ctypes.CDLL:
  lib = ctypes.CDLL(str(LIB_PATH))
  vp, i, cp = ctypes.c_void_p, ctypes.c_int, ctypes.c_char_p
  lib.rkr_open.restype, lib.rkr_open.argtypes = vp, [cp, i]
  for name in ('rkr_num_inputs', 'rkr_num_outputs'):
    getattr(lib, name).restype, getattr(lib, name).argtypes = i, [vp]
  for name in ('rkr_input_elems', 'rkr_output_elems'):
    getattr(lib, name).restype, getattr(lib, name).argtypes = i, [vp, i]
  for name in ('rkr_input_name', 'rkr_output_name'):
    getattr(lib, name).restype, getattr(lib, name).argtypes = cp, [vp, i]
  lib.rkr_set_u8.restype, lib.rkr_set_u8.argtypes = None, [vp, i, vp]
  lib.rkr_set_f32.restype, lib.rkr_set_f32.argtypes = None, [vp, i, vp]
  lib.rkr_bind_output.restype, lib.rkr_bind_output.argtypes = None, [vp, i, vp]
  lib.rkr_run.restype, lib.rkr_run.argtypes = i, [vp]
  lib.rkr_last_run_us.restype, lib.rkr_last_run_us.argtypes = ctypes.c_int64, [vp]
  lib.rkr_driver_version.restype, lib.rkr_driver_version.argtypes = cp, [vp]
  lib.rkr_close.restype, lib.rkr_close.argtypes = None, [vp]
  lib.rkr_warp_nv12.restype = None
  lib.rkr_warp_nv12.argtypes = [vp, i, i, i, i, vp, vp]
  return lib


def _ptr(a: np.ndarray) -> int:
  assert a.flags['C_CONTIGUOUS']
  return a.ctypes.data


class NpuModel:
  """Un .rknn abierto, con sus entradas por nombre."""
  def __init__(self, lib: ctypes.CDLL, path: Path, core_mask: int):
    self.lib = lib
    self.h = lib.rkr_open(str(path).encode(), core_mask)
    if not self.h:
      raise RuntimeError(f"no se pudo abrir {path} en el NPU")
    self.inputs = {lib.rkr_input_name(self.h, k).decode(): (k, lib.rkr_input_elems(self.h, k))
                   for k in range(lib.rkr_num_inputs(self.h))}
    self.outputs: dict[str, np.ndarray] = {}
    for k in range(lib.rkr_num_outputs(self.h)):
      buf = np.zeros(lib.rkr_output_elems(self.h, k), dtype=np.float32)
      lib.rkr_bind_output(self.h, k, _ptr(buf))
      self.outputs[lib.rkr_output_name(self.h, k).decode()] = buf

  def set_u8(self, name: str, a: np.ndarray) -> None:
    k, n = self.inputs[name]
    assert a.dtype == np.uint8 and a.size == n, (name, a.dtype, a.size, n)
    self.lib.rkr_set_u8(self.h, k, _ptr(a))

  def set_f32(self, name: str, a: np.ndarray) -> None:
    k, n = self.inputs[name]
    assert a.dtype == np.float32 and a.size == n, (name, a.dtype, a.size, n)
    self.lib.rkr_set_f32(self.h, k, _ptr(a))

  def run(self) -> None:
    if (ret := self.lib.rkr_run(self.h)) != 0:
      raise RuntimeError(f"fallo el NPU ({ret})")

  @property
  def last_run_ms(self) -> float:
    return self.lib.rkr_last_run_us(self.h) / 1000.


class ModelStateKA2:
  chestnut = False
  vision_input_names = ('img', 'big_img')

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool = False):
    assert not chestnut
    meta = json.loads((MODELS_DIR / 'metadata.json').read_text())
    self.output_slices = {k: slice(a, b) for k, (a, b) in meta['output_slices'].items()}
    self.lib = _load_lib()
    self.vision = NpuModel(self.lib, MODELS_DIR / 'vision_fp16.rknn', CORE_MASK_VISION)
    self.policy = NpuModel(self.lib, MODELS_DIR / 'policy_additive_mask.rknn', CORE_MASK_POLICY)
    self.driver_version = self.lib.rkr_driver_version(self.vision.h).decode()
    assert set(self.vision.inputs) == {'_unsafe_view', '_unsafe_view_1'}, self.vision.inputs
    assert set(self.policy.inputs) == {'mean_1', 'view_1', 'traffic_convention', 'action_t', 'view_2'}, self.policy.inputs
    assert self.vision.outputs['mean_1'].size == FEAT_LEN
    assert set(self.policy.outputs) == {'outputs', 'unsqueeze_8'}, self.policy.outputs
    assert self.policy.outputs['outputs'].size == meta['output_size']
    assert self.policy.outputs['unsqueeze_8'].size == FEAT_LEN

    self.cam_w, self.cam_h = cam_w, cam_h
    self.new_img = np.zeros((2, 6, 128, 256), dtype=np.uint8)
    self.img_ring = np.zeros((2, IMG_HIST, 6, 128, 256), dtype=np.uint8)
    self.img_pos = IMG_HIST - 1  # donde esta el cuadro mas nuevo
    self.vision_in = np.zeros((2, 12, 128, 256), dtype=np.uint8)
    self.desire_hist = np.zeros((DESIRE_HIST, ModelConstants.DESIRE_LEN), dtype=np.float32)
    self.feat_hist = np.zeros((FEAT_HIST, FEAT_LEN), dtype=np.float32)
    self.traffic = np.zeros((1, 2), dtype=np.float32)
    self.action_t = np.zeros((1, 2), dtype=np.float32)
    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    self.parser = Parser()
    self.m_inv = np.zeros((2, 3, 3), dtype=np.float32)
    self.timing_ms = {'vision': 0., 'policy': 0.}

  def _warp(self, i: int, buf, transform: np.ndarray) -> None:
    if isinstance(buf, np.ndarray):  # warmup
      data, w, h, stride, uv_offset = buf, self.cam_w, self.cam_h, self.cam_w, self.cam_w * self.cam_h
    else:
      data, w, h, stride, uv_offset = np.frombuffer(buf.data, dtype=np.uint8), buf.width, buf.height, buf.stride, buf.uv_offset
    self.m_inv[i] = transform
    self.lib.rkr_warp_nv12(data.ctypes.data, w, h, stride, uv_offset, _ptr(self.m_inv[i]), _ptr(self.new_img[i]))

  def run(self, bufs: Mapping, transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray], after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray]:
    for i, key in enumerate(self.vision_input_names):
      self._warp(i, bufs[key], transforms[key])

    # cola de cuadros (anillo): entra el nuevo, la vision ve el mas viejo (hace 4) y el nuevo
    self.img_pos = (self.img_pos + 1) % IMG_HIST
    self.img_ring[:, self.img_pos] = self.new_img
    oldest = (self.img_pos + 1) % IMG_HIST
    self.vision_in[:, :6] = self.img_ring[:, oldest]
    self.vision_in[:, 6:] = self.new_img

    # el deseo es un pulso en el flanco de subida (igual que ModelState de comma)
    inputs['desire_pulse'][0] = 0
    new_desire = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0).astype(np.float32)
    self.prev_desire[:] = inputs['desire_pulse']
    self.desire_hist[:-1] = self.desire_hist[1:]
    self.desire_hist[-1] = new_desire
    self.traffic[0] = inputs['traffic_convention']
    self.action_t[0] = inputs['action_t']

    self.vision.set_u8('_unsafe_view', self.vision_in[0])
    self.vision.set_u8('_unsafe_view_1', self.vision_in[1])
    self.vision.run()
    self.policy.set_f32('mean_1', self.vision.outputs['mean_1'])
    self.policy.set_f32('view_1', self.desire_hist)
    self.policy.set_f32('traffic_convention', self.traffic)
    self.policy.set_f32('action_t', self.action_t)
    self.policy.set_f32('view_2', np.ascontiguousarray(self.feat_hist[0::FEAT_STEP]))
    self.policy.run()
    if after_enqueue is not None:
      after_enqueue()
    self.timing_ms = {'vision': self.vision.last_run_ms, 'policy': self.policy.last_run_ms}

    model_output = self.policy.outputs['outputs']
    if not np.all(np.isfinite(model_output)):
      raise RuntimeError("model output not finite")
    self.feat_hist[:-1] = self.feat_hist[1:]
    self.feat_hist[-1] = self.policy.outputs['unsqueeze_8']
    return self.parser.parse_outputs({k: model_output[np.newaxis, v].copy() for k, v in self.output_slices.items()})

  def warmup(self) -> None:
    frame = np.zeros(self.cam_w * self.cam_h * 3 // 2, dtype=np.uint8)
    eye = np.eye(3, dtype=np.float32)
    dims = {'desire_pulse': ModelConstants.DESIRE_LEN, 'traffic_convention': 2, 'action_t': 2}
    self.run(dict.fromkeys(self.vision_input_names, frame), dict.fromkeys(self.vision_input_names, eye),
             {k: np.zeros(v, dtype=np.float32) for k, v in dims.items()})
    self.img_ring[:] = 0
    self.desire_hist[:] = 0
    self.feat_hist[:] = 0
    self.prev_desire[:] = 0
    self.img_pos = IMG_HIST - 1


class DMonitoringStateKA2:
  """Monitoreo del conductor de 1.0 en el NPU. Misma salida que ModelState de dmonitoringmodeld.py."""
  def __init__(self, cam_w: int, cam_h: int):
    meta = json.loads((MODELS_DIR / 'dm_metadata.json').read_text())
    self.output_slices = {k: slice(a, b) for k, (a, b) in meta['output_slices'].items()}
    self.lib = _load_lib()
    self.lib.rkr_set_u8_lut.restype = None
    self.lib.rkr_set_u8_lut.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p]
    self.lib.rkr_warp_dm.restype = None
    self.lib.rkr_warp_dm.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p]
    self.model = NpuModel(self.lib, MODELS_DIR / 'dmonitoring_fp16.rknn', int(os.getenv('KA2_NPU_MASK_DM', '4')))
    assert set(self.model.inputs) == {'permute_1', 'calib'}, self.model.inputs
    assert set(self.model.outputs) == {'outputs'}, self.model.outputs
    assert self.model.outputs['outputs'].size == meta['output_size']
    self.cam_w, self.cam_h = cam_w, cam_h
    self.img = np.zeros((16, 240, 360), dtype=np.uint8)
    # el modelo hace uint8 -> float16 / 255 en float16: misma tabla
    self.lut = (np.arange(256).astype(np.float16) / np.float16(255)).view(np.uint16).copy()
    self.calib = np.zeros((1, 3), dtype=np.float32)
    self.m_inv = np.zeros((3, 3), dtype=np.float32)
    self.numpy_inputs = {'calib': self.calib}

  def run(self, buf, calib: np.ndarray, transform: np.ndarray) -> tuple[np.ndarray, float]:
    import time
    t1 = time.perf_counter()
    self.calib[0, :] = calib
    self.m_inv[:] = transform
    if isinstance(buf, np.ndarray):
      data, w, h, stride = buf, self.cam_w, self.cam_h, self.cam_w
    else:
      data, w, h, stride = np.frombuffer(buf.data, dtype=np.uint8), buf.width, buf.height, buf.stride
    self.lib.rkr_warp_dm(data.ctypes.data, w, h, stride, _ptr(self.m_inv), _ptr(self.img))
    k, _ = self.model.inputs['permute_1']
    self.lib.rkr_set_u8_lut(self.model.h, k, _ptr(self.img), _ptr(self.lut))
    self.model.set_f32('calib', self.calib)
    self.model.run()
    return self.model.outputs['outputs'].copy(), time.perf_counter() - t1

  def warmup(self) -> None:
    frame = np.zeros(self.cam_w * self.cam_h * 3 // 2, dtype=np.uint8)
    self.run(frame, np.zeros(3, dtype=np.float32), np.eye(3, dtype=np.float32))
