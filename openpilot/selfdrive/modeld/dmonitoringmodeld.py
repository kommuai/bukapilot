#!/usr/bin/env python3
import os
import base64
from pathlib import Path
from openpilot.selfdrive.modeld.helpers import MODELS_DIR, load_oob
from tinygrad.tensor import Tensor
import time
import pickle
import numpy as np

from openpilot.cereal import messaging
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from openpilot.common.swaglog import cloudlog
from openpilot.common.hardware import KA2
from openpilot.common.realtime import config_realtime_process
from openpilot.common.transformations.model import dmonitoringmodel_intrinsics
from openpilot.common.transformations.camera import _ar_ox_fisheye, _os_fisheye
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.selfdrive.modeld.parse_model_outputs import sigmoid, safe_exp

SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')
MODEL_PKL_PATH = MODELS_DIR / 'dmonitoring_model_tinygrad.pkl'
METADATA_PATH = MODELS_DIR / 'dmonitoring_model_metadata.pkl'
DMONITORING_RKNN_PATH = MODELS_DIR / 'dmonitoring_model.rknn'


def _use_rknn_dmonitoring() -> bool:
  """Select the optional RKNN backend on KA2, with an explicit override."""
  if KA2:
    return os.getenv("KA2_RKNN_ENABLE", "0").strip() == "1"
  if os.getenv('USE_RKNN', '').strip() == '0' or os.getenv('USE_RKNN_DM', '').strip() == '0':
    return False
  requested = os.getenv('DMONITORING_BACKEND', '').lower()
  if not requested and os.getenv('USE_RKNN_DM') == '1':
    requested = 'rknn'
  if requested in ('tinygrad', 'tg'):
    return False
  if requested == 'rknn':
    if not DMONITORING_RKNN_PATH.exists() or DMONITORING_RKNN_PATH.stat().st_size <= 1024:
      raise FileNotFoundError(f"RKNN backend selected but model is absent or still an LFS pointer: {DMONITORING_RKNN_PATH}")
    return True
  if requested not in ('', 'auto'):
    raise ValueError(f"Unknown DMONITORING_BACKEND={requested!r}; expected auto, tinygrad, or rknn")
  return KA2 and DMONITORING_RKNN_PATH.exists() and DMONITORING_RKNN_PATH.stat().st_size > 1024


class ModelInputWarper:
  """Upstream Tinygrad camera-to-model transform shared by both inference backends."""
  def __init__(self, cam_w: int, cam_h: int, device: str):
    self.device = device
    self.frame_buf_params = get_nv12_info(cam_w, cam_h)
    self._blob_cache: dict[int, Tensor] = {}
    # Mali cannot sample the camera mapping in place; from_blob yields an empty warp.
    self._frame_dev: Tensor | None = None
    self._frame_np: np.ndarray | None = None
    self._frame_host = None
    self.warp_inputs_np = {'transform': np.zeros((3, 3), dtype=np.float32)}
    self.warp_inputs = {k: Tensor(v, device='NPY') for k, v in self.warp_inputs_np.items()}
    warp_path = MODELS_DIR / f'dm_warp_{cam_w}x{cam_h}_tinygrad.pkl'
    with open(warp_path, 'rb') as f:
      self.image_warp = pickle.load(f)['run']

  def run(self, buf: VisionBuf, transform: np.ndarray) -> Tensor:
    if self.device == 'CL':
      if self._frame_dev is None:
        self._frame_np = np.zeros(self.frame_buf_params[3], dtype=np.uint8)
        self._frame_host = Tensor(self._frame_np, device='NPY')._buffer()
        self._frame_dev = Tensor.empty(self.frame_buf_params[3], dtype='uint8', device=self.device).realize()
      assert self._frame_np is not None and self._frame_host is not None and self._frame_dev is not None
      np.copyto(self._frame_np, np.frombuffer(buf.data, dtype=np.uint8, count=self.frame_buf_params[3]))
      self._frame_dev._buffer().copy_from(self._frame_host)
      input_frame = self._frame_dev
    else:
      ptr = np.frombuffer(buf.data, dtype=np.uint8).ctypes.data
      # VIPC owns a ring of camera buffers; retain one Tensor wrapper per address.
      if ptr not in self._blob_cache:
        self._blob_cache[ptr] = Tensor.from_blob(ptr, (self.frame_buf_params[3],), dtype='uint8', device=self.device)
      input_frame = self._blob_cache[ptr]
    self.warp_inputs_np['transform'][:] = transform
    return self.image_warp(input_frame=input_frame, M_inv=self.warp_inputs['transform'])


class ModelState:
  inputs: dict[str, np.ndarray]
  output: np.ndarray

  def __init__(self, cam_w: int, cam_h: int):
    jits = load_oob(MODEL_PKL_PATH)
    self.DEV = jits['input_specs']['input_img'][2]
    self.input_shapes = jits['metadata']['input_shapes']
    self.output_slices = pickle.loads(base64.b64decode(jits['metadata']['metadata']['output_slices']))

    self.numpy_inputs = {
      'calib': np.zeros(self.input_shapes['calib'], dtype=np.float32),
    }

    self.warper = ModelInputWarper(cam_w, cam_h, self.DEV)
    self.tensor_inputs = {k: Tensor(v, device=self.DEV).realize() for k,v in self.numpy_inputs.items()}
    self.calib_host = Tensor(self.numpy_inputs['calib'], device='NPY')._buffer()
    self.model_run = jits['run']
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize() for name, (shape, dtype, device) in jits['output_specs'].items()}

  def run(self, buf: VisionBuf, calib: np.ndarray, transform: np.ndarray) -> tuple[np.ndarray, float]:
    self.numpy_inputs['calib'][0,:] = calib

    t1 = time.perf_counter()
    self.tensor_inputs['calib']._buffer().copy_from(self.calib_host)

    self.tensor_inputs['input_img'] = self.warper.run(buf, transform)

    self.model_run(output_buffers=self.outputs, **self.tensor_inputs)
    output = self.outputs['outputs'].numpy().astype(np.float32).reshape(-1)

    t2 = time.perf_counter()
    return output, t2 - t1


class ModelStateRKNN:
  """RKNN inference using upstream camera preprocessing and output contracts."""
  def __init__(self, cam_w: int, cam_h: int):
    jits = load_oob(MODEL_PKL_PATH)
    self.input_shapes = jits['metadata']['input_shapes']
    self.output_slices = pickle.loads(base64.b64decode(jits['metadata']['metadata']['output_slices']))
    output_shape, _, _ = jits['output_specs']['outputs']
    self.numpy_inputs = {'calib': np.zeros(self.input_shapes['calib'], dtype=np.float32)}
    self.warper = ModelInputWarper(cam_w, cam_h, jits['input_specs']['input_img'][2])
    self.output_size = int(np.prod(output_shape))
    self.direct = None
    if KA2:
      from openpilot.selfdrive.modeld.ka2_dm import DirectMonitoring
      self.direct = DirectMonitoring(DMONITORING_RKNN_PATH, self.input_shapes, self.output_size, cam_w, cam_h)
      cloudlog.info("KA2 driver monitoring using direct FP16 inputs, %d outputs", self.output_size)
      return
    self._rknn_cpp = None
    self._rknn = None
    try:
      from openpilot.selfdrive.modeld.runners.dmonitoring_rknnmodel_pyx import DMonitoringRKNNRunnerCpp
      self._rknn_cpp = DMonitoringRKNNRunnerCpp(str(DMONITORING_RKNN_PATH), self.output_size)
      cloudlog.warning("dmonitoringmodeld RKNN: using C++ runner (NPU cores 0+1)")
    except (ImportError, ModuleNotFoundError) as e:
      cloudlog.warning("dmonitoringmodeld RKNN: C++ extension unavailable (%s), trying rknnlite", e)
      from openpilot.selfdrive.modeld.runners.dmonitoring_rknn import DMonitoringRKNNRunner
      metadata = {'input_shapes': self.input_shapes, 'output_slices': self.output_slices}
      self._rknn = DMonitoringRKNNRunner(MODELS_DIR, metadata, tuple(output_shape))

  def run(self, buf: VisionBuf, calib: np.ndarray, transform: np.ndarray) -> tuple[np.ndarray, float]:
    if self.direct is not None:
      return self.direct.run(buf, calib, transform, self.warper)
    self.numpy_inputs['calib'][0, :] = calib
    input_img = self.warper.run(buf, transform).numpy().reshape(self.input_shapes['input_img'])
    t1 = time.perf_counter()
    if self._rknn_cpp is not None:
      output = self._rknn_cpp.run(input_img, self.numpy_inputs['calib'])
      gpu_time = self._rknn_cpp.get_run_us() / 1e6
    else:
      output = self._rknn.run(input_img, self.numpy_inputs['calib'])
      gpu_time = time.perf_counter() - t1
    return np.asarray(output, dtype=np.float32).reshape(-1), gpu_time

def slice_outputs(model_outputs, output_slices):
  return  {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}

def parse_model_output(model_output):
  parsed = {}
  parsed['wheel_on_right'] = sigmoid(model_output['wheel_on_right'])
  for ds_suffix in ['lhd', 'rhd']:
    face_descs = model_output[f'face_descs_{ds_suffix}']
    parsed[f'face_descs_{ds_suffix}'] = face_descs[:, :-6]
    parsed[f'face_descs_{ds_suffix}_std'] = safe_exp(face_descs[:, -6:])
    for key in ['face_prob', 'left_eye_prob', 'right_eye_prob','left_blink_prob', 'right_blink_prob', 'sunglasses_prob', 'using_phone_prob', 'sleep_prob']:
      parsed[f'{key}_{ds_suffix}'] = sigmoid(model_output[f'{key}_{ds_suffix}'])
  return parsed

def fill_driver_data(msg, model_output, ds_suffix):
  msg.faceOrientation = model_output[f'face_descs_{ds_suffix}'][0, :3].tolist()
  msg.faceOrientationStd = model_output[f'face_descs_{ds_suffix}_std'][0, :3].tolist()
  msg.facePosition = model_output[f'face_descs_{ds_suffix}'][0, 3:5].tolist()
  msg.facePositionStd = model_output[f'face_descs_{ds_suffix}_std'][0, 3:5].tolist()
  msg.faceProb = model_output[f'face_prob_{ds_suffix}'][0, 0].item()
  msg.leftEyeProb = model_output[f'left_eye_prob_{ds_suffix}'][0, 0].item()
  msg.rightEyeProb = model_output[f'right_eye_prob_{ds_suffix}'][0, 0].item()
  msg.leftBlinkProb = model_output[f'left_blink_prob_{ds_suffix}'][0, 0].item()
  msg.rightBlinkProb = model_output[f'right_blink_prob_{ds_suffix}'][0, 0].item()
  msg.sunglassesProb = model_output[f'sunglasses_prob_{ds_suffix}'][0, 0].item()
  msg.phoneProb = model_output[f'using_phone_prob_{ds_suffix}'][0, 0].item()
  msg.sleepProb = model_output[f'sleep_prob_{ds_suffix}'][0, 0].item()

def get_driverstate_packet(model_output, frame_id: int, location_ts: int, exec_time: float, gpu_exec_time: float):
  msg = messaging.new_message('driverStateV2', valid=True)
  ds = msg.driverStateV2
  ds.frameId = frame_id
  ds.modelExecutionTime = exec_time
  ds.gpuExecutionTime = gpu_exec_time
  ds.rawPredictions = model_output['raw_pred']
  ds.wheelOnRightProb = model_output['wheel_on_right'][0, 0].item()
  fill_driver_data(ds.leftDriverData, model_output, 'lhd')
  fill_driver_data(ds.rightDriverData, model_output, 'rhd')
  return msg


def main():
  config_realtime_process(5 if KA2 else 7, 5)

  cloudlog.warning("connecting to cabin stream")
  vipc_client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_CABIN, True)
  while not vipc_client.connect(False):
    time.sleep(0.1)
  assert vipc_client.is_connected()
  cam_w, cam_h = vipc_client.width, vipc_client.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected with buffer size: {vipc_client.buffer_len}")

  if KA2 and _use_rknn_dmonitoring():
    from openpilot.selfdrive.modeld.ka2.npu_model import DMonitoringStateKA2
    cloudlog.warning("using KA2 CPU-warp/RKNN dmonitoring backend")
    model = DMonitoringStateKA2(cam_w, cam_h)
  elif _use_rknn_dmonitoring():
    cloudlog.warning("using RKNN dmonitoring backend")
    model = ModelStateRKNN(cam_w, cam_h)
  else:
    cloudlog.warning("using upstream Tinygrad dmonitoring backend")
    model = ModelState(cam_w, cam_h)
  cloudlog.warning("models loaded, dmonitoringmodeld starting")

  sm = SubMaster(["extrinsicsCalibration"])
  pm = PubMaster(["driverStateV2"])

  calib = np.zeros(model.numpy_inputs['calib'].size, dtype=np.float32)
  model_transform = None

  while True:
    buf = vipc_client.recv()
    if buf is None:
      continue

    if model_transform is None:
      cam = _os_fisheye if buf.width == _os_fisheye.width else _ar_ox_fisheye
      model_transform = np.linalg.inv(np.dot(dmonitoringmodel_intrinsics, np.linalg.inv(cam.intrinsics))).astype(np.float32)

    sm.update(0)
    if sm.updated["extrinsicsCalibration"]:
      calib[:] = np.array(sm["extrinsicsCalibration"].rpyCalib)

    t1 = time.perf_counter()
    model_output, gpu_execution_time = model.run(buf, calib, model_transform)
    t2 = time.perf_counter()
    raw_pred = model_output.tobytes() if SEND_RAW_PRED else b''
    model_output = slice_outputs(model_output, model.output_slices)
    model_output = parse_model_output(model_output)
    model_output['raw_pred'] = raw_pred
    msg = get_driverstate_packet(model_output, vipc_client.frame_id, vipc_client.timestamp_sof, t2 - t1, gpu_execution_time)
    pm.send("driverStateV2", msg)


if __name__ == "__main__":
  try:
    main()
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
