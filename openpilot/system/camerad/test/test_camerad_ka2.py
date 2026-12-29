#!/usr/bin/env python3
import time

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import KA2
from openpilot.selfdrive.test.helpers import processes_context
from openpilot.tools.lib.log_time_series import msgs_to_time_series

CAMERAS = ("roadCameraState", "driverCameraState", "wideRoadCameraState")
TEST_TIMESPAN = 10


@pytest.mark.skipif(not KA2, reason="KA2 camera timing check")
def test_camera_phase_stability():
  logs = []
  with processes_context(["camerad"]):
    sockets = [messaging.sub_sock(service, conflate=False, timeout=100) for service in CAMERAS]
    ready = [False] * len(sockets)
    deadline = time.monotonic() + 30
    while not all(ready):
      if time.monotonic() >= deadline:
        missing = [CAMERAS[i] for i, seen in enumerate(ready) if not seen]
        raise RuntimeError(f"camerad did not publish all streams during startup: {missing}")
      for i, sock in enumerate(sockets):
        messages = messaging.drain_sock(sock)
        if messages:
          ready[i] = True
          logs.extend(messages)

    start = time.monotonic()
    while time.monotonic() - start < TEST_TIMESPAN:
      for sock in sockets:
        logs.extend(messaging.drain_sock(sock))

  time_series = msgs_to_time_series(logs)
  frame_times = {
    camera: dict(zip(time_series[camera]["frameId"], time_series[camera]["timestampSof"], strict=True))
    for camera in CAMERAS
  }
  common_frames = set.intersection(*(set(times) for times in frame_times.values()))
  assert len(common_frames) > 20, f"not enough common camera frames: {len(common_frames)}"

  reference = CAMERAS[0]
  offsets = {
    camera: np.median([frame_times[camera][frame] - frame_times[reference][frame] for frame in common_frames])
    for camera in CAMERAS
  }
  residuals = [
    max(frame_times[camera][frame] - offsets[camera] for camera in CAMERAS)
    - min(frame_times[camera][frame] - offsets[camera] for camera in CAMERAS)
    for frame in common_frames
  ]
  max_residual_ms = max(residuals) / 1e6
  assert max_residual_ms <= 1.1, f"camera phase drift exceeds 1.1 ms: {max_residual_ms:.3f} ms"


if __name__ == "__main__":
  raise SystemExit(pytest.main([__file__]))
