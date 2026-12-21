# Python version of openpilot/system/camerad/cameras/nv12_info.h
# Calculations from media/msm_media_info.h (VENUS_BUFFER_SIZE)
import os

def align(val: int, alignment: int) -> int:
  return ((val + alignment - 1) // alignment) * alignment

def get_nv12_info(width: int, height: int) -> tuple[int, int, int, int]:
  """Returns (stride, y_height, uv_height, buffer_size) for NV12 frame dimensions."""
  # KA2 camerad publishes tightly packed NV12 (stride == width). Venus padding
  # describes Qualcomm camera buffers and does not match these VisionIPC sizes.
  if os.path.exists('/KA2'):
    stride = width
    y_height = height
    uv_height = height // 2
    return stride, y_height, uv_height, stride * (y_height + uv_height)

  stride = align(width, 128)
  y_height = align(height, 32)
  uv_height = align(height // 2, 16)

  # VENUS_BUFFER_SIZE for NV12
  y_plane = stride * y_height
  uv_plane = stride * uv_height + 4096
  size = y_plane + uv_plane + max(16 * 1024, 8 * stride)
  size = align(size, 4096)
  size += align(width, 512) * 512  # kernel padding for non-aligned frames
  size = align(size, 4096)

  return stride, y_height, uv_height, size
