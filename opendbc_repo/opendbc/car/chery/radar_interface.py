"""Decode Jetour T1 camera tracks on bus 2. Frame 0x3ED holds the center track;
0x3FA holds the left and right tracks. Estimate relative speed from range history."""
from collections import deque
from opendbc.car import structs
from opendbc.car.chery.values import CAR
from opendbc.car.interfaces import RadarInterfaceBase

RadarData = structs.RadarData
CAMERA_BUS = 2
CENTER_MESSAGE = 0x3ED
SIDE_MESSAGE = 0x3FA
HISTORY_WINDOW = 0.6  # Range history in seconds.
MIN_SAMPLES = 6  # Six samples at 20 Hz before publishing.
DISTANCE_JUMP = 3.0  # Minimum range jump that resets a track.
V_MAX = 30.0  # Maximum estimated relative speed.
MAX_LATERAL_DISTANCE = 1.2  # Reject tracks too far to either side.
MESSAGE_TIMEOUT = 0.3


def decode_object(dat, k):
  if len(dat) < k + 3:
    return None
  x = (dat[k] << 16) | (dat[k + 1] << 8) | dat[k + 2]
  if not (x >> 23) & 1:
    return None
  d = ((x >> 11) & 0xFF) * 0.5
  if d <= 0.0:
    return None
  return (x >> 19) & 0xF, d, ((x & 0x7FF) - 1000) * 0.05


class _RadarTrack:
  def __init__(self):
    self.history = deque()
    self.object_type = None
    self.point = None

  def clear(self):
    self.history.clear()
    self.object_type = None
    self.point = None

  def expire(self, t):
    """Drop a point when its source address has stopped updating."""
    if self.history and t - self.history[-1][0] > MESSAGE_TIMEOUT:
      self.clear()

  def update(self, t, target, next_id):
    """Update the track in seconds and return a point when it is ready."""
    if target is None:
      self.clear()
      return None
    object_type, d, y = target
    if self.history:
      d_prev = self.history[-1][1]
      if object_type != self.object_type or abs(d - d_prev) > max(DISTANCE_JUMP, 0.25 * d_prev) or t - self.history[-1][0] > MESSAGE_TIMEOUT:
        self.clear()
    self.object_type = object_type
    self.history.append((t, d))
    while self.history and t - self.history[0][0] > HISTORY_WINDOW:
      self.history.popleft()
    if len(self.history) < MIN_SAMPLES:
      return None
    ts = [p[0] for p in self.history]
    ds = [p[1] for p in self.history]
    tm = sum(ts) / len(ts)
    dm = sum(ds) / len(ds)
    den = sum((a - tm) ** 2 for a in ts)
    if den <= 0.0:
      return None
    v = sum((a - tm) * (b - dm) for a, b in zip(ts, ds, strict=True)) / den
    v = min(max(v, -V_MAX), V_MAX)
    if self.point is None:
      self.point = RadarData.RadarPoint()
      self.point.trackId = next_id()
    self.point.dRel = d  # Range from the front of the car.
    self.point.yRel = y  # Positive is left, as in openpilot.
    self.point.vRel = v
    return self.point


class RadarInterface(RadarInterfaceBase):
  """Use the Jetour T1 camera tracks as radar input."""

  def __init__(self, CP):
    super().__init__(CP)
    self.t1 = CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV
    self.tracks = [_RadarTrack(), _RadarTrack(), _RadarTrack()]  # Center, left, right.

  def _next_id(self):
    self.track_id += 1
    return self.track_id

  def update(self, can_strings):
    if not self.t1:
      return super().update(can_strings)
    received = False
    latest_t = None
    for entry in can_strings:
      t = entry[0] * 1e-9
      latest_t = t if latest_t is None else max(latest_t, t)
      for address, dat, src in entry[1]:
        if src != CAMERA_BUS:
          continue
        if address == CENTER_MESSAGE:
          self.tracks[0].update(t, decode_object(dat, 0), self._next_id)
          received = True
        elif address == SIDE_MESSAGE:
          self.tracks[1].update(t, decode_object(dat, 0), self._next_id)
          self.tracks[2].update(t, decode_object(dat, 3), self._next_id)
          received = True
    if latest_t is not None:
      for track in self.tracks:
        track.expire(latest_t)
    if not received:
      return None
    ret = RadarData()
    ret.points = [o.point for o in self.tracks if o.point is not None and abs(o.point.yRel) <= MAX_LATERAL_DISTANCE]
    return ret
