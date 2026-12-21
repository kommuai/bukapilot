"""Direct FP16 inputs for the KA2 full driver monitoring graph."""
import ctypes as ct
from pathlib import Path

import numpy as np

from openpilot.common.transformations.model import DM_INPUT_SIZE
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info


class DirectMonitoring:
  def __init__(self, path: Path, input_shapes, output_size: int, width: int, height: int):
    self.lib = ct.CDLL(str(Path(__file__).with_name('libka2_dm.so')))
    self.lib.dm_open.argtypes = [ct.c_char_p, ct.c_uint32, ct.c_uint32, ct.c_uint32, ct.POINTER(ct.c_void_p)]
    self.lib.dm_close.argtypes = [ct.c_void_p]
    self.lib.dm_close.restype = None
    self.lib.dm_input.argtypes = [ct.c_void_p, ct.c_uint]
    self.lib.dm_input.restype = ct.POINTER(ct.c_uint16)
    self.lib.dm_run.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_uint32, ct.POINTER(ct.c_int64)]
    self.ctx = ct.c_void_p()
    image_size, calib_size = (int(np.prod(input_shapes[k])) for k in ('input_img', 'calib'))
    if image_size != np.prod(DM_INPUT_SIZE) or calib_size != 3:
      raise ValueError(f"Unexpected monitoring inputs {input_shapes}")
    rc = self.lib.dm_open(bytes(path), image_size, calib_size, output_size, ct.byref(self.ctx))
    if rc:
      reason = {-100: "image layout", -101: "calibration layout", -102: "I/O count",
                -103: f"expected {output_size} outputs"}.get(rc, "RKNN initialization")
      raise RuntimeError(f"Driver monitoring {reason} failed ({rc})")

    self.image = np.ctypeslib.as_array(self.lib.dm_input(self.ctx, 0), (image_size,)).view(np.float16).reshape(DM_INPUT_SIZE[::-1])
    self.calib = np.ctypeslib.as_array(self.lib.dm_input(self.ctx, 1), (calib_size,)).view(np.float16)
    self.output = np.empty(output_size, dtype=np.float32)
    self.width, self.height = width, height
    self.stride = get_nv12_info(width, height)[0]

  def __del__(self):
    if getattr(self, 'ctx', None):
      self.lib.dm_close(self.ctx)

  def crop(self, buf, transform: np.ndarray) -> bool:
    # KA2 cabin intrinsics give an integer translation. Keep the original warp for any other transform.
    dx, dy = transform[:2, 2]
    if not (float(dx).is_integer() and float(dy).is_integer() and
            np.array_equal(transform, [[1, 0, dx], [0, 1, dy], [0, 0, 1]])):
      return False
    x, y = int(dx), int(dy)
    w, h = DM_INPUT_SIZE
    left, top = max(0, -x), max(0, -y)
    right, bottom = min(w, self.width - x), min(h, self.height - y)
    luma = np.frombuffer(buf.data, np.uint8, count=self.height * self.stride).reshape(self.height, self.stride)
    if right <= left or bottom <= top:
      self.image.fill(16)
      return True
    self.image[:top].fill(16)
    self.image[bottom:].fill(16)
    self.image[top:bottom, :left].fill(16)
    self.image[top:bottom, right:].fill(16)
    self.image[top:bottom, left:right] = luma[y + top:y + bottom, x + left:x + right]
    return True

  def run(self, buf, calib, transform, warper):
    if not self.crop(buf, transform):
      self.image[:] = warper.run(buf, transform).numpy().reshape(self.image.shape)
    self.calib[:] = calib.reshape(-1)
    duration = ct.c_int64()
    rc = self.lib.dm_run(self.ctx, self.output.ctypes.data, self.output.nbytes, ct.byref(duration))
    if rc:
      raise RuntimeError(f"Driver monitoring RKNN inference failed ({rc})")
    return self.output, duration.value / 1e6
