#!/usr/bin/env python3
# BYD front radar: same framing pattern as toyota/honda/gm (single update(), CANParser, trigger frame).
import math
import time
from dataclasses import dataclass

from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.structs import RadarData
from opendbc.car.byd.values import CANBUS, DBC, CAR

RADAR_START_ADDR = 0x280
RADAR_MSG_COUNT = 10
SEAL6_RADAR_START_ADDR = 0x670
SEAL6_RADAR_MSG_COUNT = 16
SEAL6_RECORDS_PER_MESSAGE = 2
RADAR_FREQ_HZ = 20
SEAL6_RADAR_TIMEOUT_NS = 250_000_000
BUMPER_OFFSET_M = 4.0
SEAL6_DREL_VISION_BIAS_M = 0.375


@dataclass(frozen=True)
class _Persistence:
  conf_on: float = 0.75
  conf_off: float = 0.50
  valid_cnt_on: int = 5
  miss_max: int = 15
  history_frames: int = 10


@dataclass(frozen=True)
class _LegacyGates:
  drel_min: float = 0.75
  drel_max: float = 200.0
  yrel_abs_max: float = 1.5
  vrel_abs_max: float = 60.0
  arel_abs_max: float = 12.0


@dataclass(frozen=True)
class _MotionMatch:
  max_y: float = 0.8
  max_v: float = 4.0

  def d_gate(self, speed_mps: float) -> float:
    return min(2.5, max(1.0, abs(speed_mps) / RADAR_FREQ_HZ + 0.75))

  def ok(self, pred_d: float, d: float, y_a: float, y_b: float, v_a: float, v_b: float, *, d_gate: float | None = None) -> bool:
    gate = self.d_gate(v_a) if d_gate is None else d_gate
    return abs(pred_d - d) <= gate and abs(y_a - y_b) <= self.max_y and abs(v_a - v_b) <= self.max_v


@dataclass(frozen=True)
class _Seal6Gates:
  invalid_drel_min: float = 0.5
  drel_max: float = 250.0
  yrel_abs_max: float = 1.2
  far_drel_m: float = 100.0
  far_yrel_abs_max: float = 0.85
  far_valid_cnt_on: int = 8
  vrel_abs_max: float = 16.0
  arel_abs_max: float = 4.0
  low_speed_v_ego_max: float = 4.0
  low_speed_yrel_abs_max: float = 1.0
  stopped_v_ego_max: float = 0.1
  stopped_yrel_abs_max: float = 0.5
  low_speed_snap_m: float = 1.25
  low_speed_close_drel: float = 25.0
  low_speed_close_valid_cnt: int = 10
  side_return_yrel_min: float = 0.45
  center_return_yrel_max: float = 0.40
  side_return_min_range_advantage: float = 1.5
  conflict_range_m: float = 3.0
  conflict_vrel_delta: float = 6.0
  conflict_lateral_delta_m: float = 0.75
  conflict_vrel_min: float = 5.0
  conflict_co_moving_vrel_max: float = 2.0
  conflict_hold_ns: int = 2_000_000_000
  steer_stable_window_ns: int = 200_000_000
  steer_stable_min_span_ns: int = 100_000_000
  steer_stable_max_spread_deg: float = 2.0
  curve_min_steer_angle_deg: float = 3.0
  curve_min_range_m: float = 8.0
  curve_max_range_m: float = 45.0
  curve_path_yrel_max: float = 1.8


PERSIST = _Persistence()
LEGACY = _LegacyGates()
MATCH = _MotionMatch()
SEAL6 = _Seal6Gates()


def _create_radar_can_parser(CP):
  dbc = DBC[CP.carFingerprint]
  if Bus.radar not in dbc:
    return None
  msg_count = SEAL6_RADAR_MSG_COUNT if CP.carFingerprint == CAR.BYD_SEAL6 else RADAR_MSG_COUNT
  messages = [(f"RADAR_TRACK_{i:02d}", RADAR_FREQ_HZ) for i in range(msg_count)]
  return CANParser(dbc[Bus.radar], messages, CANBUS.radar_bus)


def _read_legacy_track(msg, v_ego: float, a_ego: float):
  long_dist = float(msg.get("LONG_DIST", 255.0))
  meas_ok = long_dist < 255.0
  conf = float(msg.get("CONFIDENCE", 0.0))
  dRel = float(msg.get("LONG_DIST", 255.0)) - BUMPER_OFFSET_M
  yRel = float(msg.get("LAT_DIST", 0.0))
  vRel = float(msg.get("VLEAD", 0.0)) - v_ego
  aRel = float(msg.get("ALEAD", 0.0)) - a_ego
  return conf, meas_ok, dRel, yRel, vRel, aRel


def _read_seal6_record(msg, record_index: int):
  suffix = "_2" if record_index == 1 else ""
  valid = bool(msg.get(f"VALID{suffix}", 0))
  dRel = float(msg.get(f"DREL{suffix}", 0.0)) + SEAL6_DREL_VISION_BIAS_M
  yRel = float(msg.get(f"YREL{suffix}", 0.0))
  vRel = float(msg.get(f"VREL{suffix}", 0.0))
  aRel = float(msg.get(f"AREL{suffix}", 0.0))
  meas_ok = valid and SEAL6.invalid_drel_min < dRel <= SEAL6.drel_max
  conf = 0.95 if meas_ok else 0.0
  return conf, meas_ok, dRel, yRel, vRel, aRel


class RadarInterface(RadarInterfaceBase):
  """BYD radar parser with confidence and persistence filtering."""

  def __init__(self, CP):
    super().__init__(CP)

    self.seal6_radar = CP.carFingerprint == CAR.BYD_SEAL6
    self.radar_msg_count = SEAL6_RADAR_MSG_COUNT if self.seal6_radar else RADAR_MSG_COUNT
    self.radar_slot_count = self.radar_msg_count * (SEAL6_RECORDS_PER_MESSAGE if self.seal6_radar else 1)
    radar_start = SEAL6_RADAR_START_ADDR if self.seal6_radar else RADAR_START_ADDR

    self.trigger_msg = radar_start + self.radar_msg_count - 1
    self.slot_track_id: dict[int, int] = {}
    self.valid_cnt = {i: 0 for i in range(self.radar_slot_count)}
    self.miss_cnt = {i: 0 for i in range(self.radar_slot_count)}
    self.measured_slots: set[int] = set()

    self.rcp = None if CP.radarUnavailable else _create_radar_can_parser(CP)
    self.speed_cp = None
    if not CP.radarUnavailable and Bus.pt in DBC[CP.carFingerprint]:
      pt_messages = [("WHEEL_SPEED", 50)]
      if self.seal6_radar:
        pt_messages.append(("STEER_MODULE_2", 100))
      self.speed_cp = CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CANBUS.main_bus)

    self.track_history: dict[int, tuple[float, float, float, int]] = {}
    self.MAX_HISTORY_FRAMES = PERSIST.history_frames
    self.seal6_prev_drel: dict[int, float] = {}
    self.seal6_last_trigger_monotonic_ns: int | None = None
    self.seal6_last_trigger_event_ns: int | None = None
    self.seal6_freshness_expired = False
    self.seal6_steering_samples: list[tuple[int, float]] = []
    self.seal6_conflict_until_ns: dict[int, int] = {}

  def _slot_layout(self, slot: int) -> tuple[int, int, int]:
    if self.seal6_radar:
      message_slot = slot % self.radar_msg_count
      record_index = slot // self.radar_msg_count
      address = SEAL6_RADAR_START_ADDR + message_slot
    else:
      message_slot = slot
      record_index = 0
      address = RADAR_START_ADDR + message_slot
    return message_slot, record_index, address

  def _ego_speed_accel(self) -> tuple[float, float]:
    if self.speed_cp is None:
      return 0.0, 0.0
    vl = self.speed_cp.vl["WHEEL_SPEED"]
    speeds = (float(vl[k]) for k in ("WHEELSPEED_FL", "WHEELSPEED_FR", "WHEELSPEED_BL", "WHEELSPEED_BR"))
    v_ego = sum(speeds) / 4.0 * CV.KPH_TO_MS * self.CP.wheelSpeedFactor
    return v_ego, 0.0

  def _seal6_update_steering_history(self):
    if not self.seal6_radar or self.speed_cp is None:
      return
    try:
      steering_timestamp_ns = int(self.speed_cp.ts_nanos["STEER_MODULE_2"]["STEER_ANGLE_2"])
      steering_angle_deg = float(self.speed_cp.vl["STEER_MODULE_2"]["STEER_ANGLE_2"])
    except (AttributeError, KeyError, TypeError, ValueError):
      return
    if steering_timestamp_ns <= 0 or not math.isfinite(steering_angle_deg):
      return

    samples = self.seal6_steering_samples
    if samples and steering_timestamp_ns < samples[-1][0]:
      samples.clear()
    elif samples and steering_timestamp_ns == samples[-1][0]:
      return
    samples.append((steering_timestamp_ns, steering_angle_deg))
    self.seal6_steering_samples = [s for s in samples if steering_timestamp_ns - s[0] <= SEAL6.steer_stable_window_ns]

  def _seal6_curve_path_lateral_error(self, dRel: float, yRel: float, v_ego: float) -> float | None:
    if (not self.seal6_radar or self.speed_cp is None or v_ego < SEAL6.low_speed_v_ego_max or
        not SEAL6.curve_min_range_m <= dRel <= SEAL6.curve_max_range_m):
      return None
    try:
      now_ns = int(self.speed_cp._last_update_nanos)
      wheelbase = float(self.CP.wheelbase)
      steer_ratio = float(self.CP.steerRatio)
    except (AttributeError, TypeError, ValueError):
      return None
    if now_ns <= 0 or wheelbase <= 0.0 or steer_ratio <= 0.0:
      return None

    samples = [(ts, angle) for ts, angle in self.seal6_steering_samples if 0 <= now_ns - ts <= SEAL6.steer_stable_window_ns]
    angles = [angle for _, angle in samples]
    if (len(samples) < 3 or samples[-1][0] - samples[0][0] < SEAL6.steer_stable_min_span_ns or
        max(angles) - min(angles) > SEAL6.steer_stable_max_spread_deg):
      return None
    steering_angle_deg = sum(angles) / len(angles)
    if abs(steering_angle_deg) < SEAL6.curve_min_steer_angle_deg:
      return None

    curvature = -math.tan(math.radians(steering_angle_deg / steer_ratio)) / wheelbase
    curve_x = curvature * dRel
    if abs(curve_x) >= 0.8:
      return None
    camera_path_y = (1.0 - math.sqrt(1.0 - curve_x * curve_x)) / curvature
    return yRel - (-camera_path_y)

  def _seal6_low_speed_untrusted(self, slot: int, dRel: float, yRel: float, vRel: float, v_ego: float,
                                 prev_drel: float | None) -> bool:
    return (v_ego < SEAL6.low_speed_v_ego_max and abs(yRel) <= 0.5 and
            LEGACY.drel_min <= dRel <= SEAL6.low_speed_close_drel and prev_drel is not None and
            abs(dRel - prev_drel) > SEAL6.low_speed_snap_m and abs(vRel) < 1.0)

  def _read_track(self, msg, v_ego, a_ego, slot: int | None = None, record_index: int = 0):
    if self.seal6_radar:
      conf, meas_ok, dRel, yRel, vRel, aRel = _read_seal6_record(msg, record_index)
      if slot is not None and meas_ok:
        self.seal6_prev_drel[slot] = dRel
      return conf, meas_ok, dRel, yRel, vRel, aRel
    return _read_legacy_track(msg, v_ego, a_ego)

  def _lateral_gate(self, dRel: float, yRel: float, v_ego: float) -> tuple[float, float, int]:
    if self.seal6_radar:
      yrel_base = SEAL6.yrel_abs_max
      if dRel > SEAL6.far_drel_m:
        yrel_base = min(yrel_base, SEAL6.far_yrel_abs_max)
      if abs(v_ego) < SEAL6.stopped_v_ego_max:
        yrel_base = min(yrel_base, SEAL6.stopped_yrel_abs_max)
      elif v_ego < SEAL6.low_speed_v_ego_max:
        yrel_base = min(yrel_base, SEAL6.low_speed_yrel_abs_max)
      lateral_limit = yrel_base if dRel <= 30.0 else yrel_base * 0.7
      lateral_error = yRel
      curve_err = self._seal6_curve_path_lateral_error(dRel, yRel, v_ego)
      if curve_err is not None:
        lateral_error, lateral_limit = curve_err, SEAL6.curve_path_yrel_max
      valid_cnt_on = PERSIST.valid_cnt_on
      if dRel > SEAL6.far_drel_m:
        valid_cnt_on = SEAL6.far_valid_cnt_on
      elif v_ego < SEAL6.low_speed_v_ego_max and abs(yRel) <= 0.5 and dRel <= SEAL6.low_speed_close_drel:
        valid_cnt_on = max(valid_cnt_on, SEAL6.low_speed_close_valid_cnt)
      return lateral_error, lateral_limit, valid_cnt_on

    lateral_limit = LEGACY.yrel_abs_max if dRel <= 30.0 else LEGACY.yrel_abs_max * 0.7
    return yRel, lateral_limit, PERSIST.valid_cnt_on

  def _plausible(self, meas_ok: bool, dRel: float, lateral_error: float, lateral_limit: float,
                 vRel: float, aRel: float) -> bool:
    if not meas_ok:
      return False
    drel_max = SEAL6.drel_max if self.seal6_radar else LEGACY.drel_max
    vrel_max = SEAL6.vrel_abs_max if self.seal6_radar else LEGACY.vrel_abs_max
    arel_max = SEAL6.arel_abs_max if self.seal6_radar else LEGACY.arel_abs_max
    return (LEGACY.drel_min <= dRel <= drel_max and abs(lateral_error) <= lateral_limit and
            abs(vRel) <= vrel_max and abs(aRel) <= arel_max)

  def _track_moving_away(self, slot: int, dRel: float, lateral_error: float, lateral_limit: float,
                        vRel: float, meas_ok: bool, valid_cnt_on: int) -> bool:
    if slot not in self.pts:
      return False
    pt = self.pts[slot]
    if abs(lateral_error) > lateral_limit * 1.2:
      return True
    if meas_ok and dRel > pt.dRel + 3.0 and vRel > 2.0:
      return True
    return abs(lateral_error) > lateral_limit and self.valid_cnt[slot] >= valid_cnt_on

  def update(self, can_strings):
    if self.rcp is None:
      return super().update(None)

    vls = self.rcp.update(can_strings)
    now_ns = time.monotonic_ns()
    event_ns = self.rcp._last_update_nanos if can_strings else None
    trigger_received = self.trigger_msg in vls
    trigger_event_ns = None
    if trigger_received:
      timestamps = self.rcp.message_states[self.trigger_msg].timestamps
      trigger_event_ns = timestamps[-1] if timestamps else None

    freshness_expired = self._seal6_check_freshness(now_ns, event_ns, trigger_received, trigger_event_ns)
    self.updated_messages.update(vls)
    if self.speed_cp is not None:
      self.speed_cp.update(can_strings)
      self._seal6_update_steering_history()
    v_ego, a_ego = self._ego_speed_accel()

    if self.trigger_msg not in self.updated_messages:
      if freshness_expired:
        ret = RadarData()
        ret.errors.canError = True
        return ret
      return None

    previous_tracks = None
    if self.seal6_radar:
      previous_tracks = {slot: (pt.trackId, pt.dRel, pt.yRel, pt.vRel) for slot, pt in self.pts.items()}

    rr = self._update(self.updated_messages, v_ego, a_ego)
    if previous_tracks is not None:
      self._seal6_reassociate_track_ids(previous_tracks)
      self._seal6_suppress_conflicting_returns(event_ns or now_ns)
      rr.points = list(self.pts.values())
    self.updated_messages.clear()
    return rr

  def _seal6_check_freshness(self, now_ns: int, event_ns: int | None, trigger_received: bool,
                             trigger_event_ns: int | None) -> bool:
    if not self.seal6_radar:
      return False

    last_event_ns = self.seal6_last_trigger_event_ns
    event_clock_valid = event_ns is not None and last_event_ns is not None
    expired_now = not self.seal6_freshness_expired and (
      (event_clock_valid and (event_ns < last_event_ns or event_ns - last_event_ns > SEAL6_RADAR_TIMEOUT_NS)) or
      (not event_clock_valid and self.seal6_last_trigger_monotonic_ns is not None and
       now_ns - self.seal6_last_trigger_monotonic_ns > SEAL6_RADAR_TIMEOUT_NS)
    )
    if expired_now:
      self._seal6_reset_tracks()
      self.updated_messages.clear()
      self.seal6_freshness_expired = True
    if trigger_received:
      self.seal6_last_trigger_monotonic_ns = now_ns
      if trigger_event_ns is not None:
        self.seal6_last_trigger_event_ns = trigger_event_ns
      self.seal6_freshness_expired = False
    return expired_now

  def _seal6_reset_tracks(self):
    for slot in range(self.radar_slot_count):
      self._kill_slot(slot)
    self.track_history.clear()
    self.slot_track_id.clear()
    self.seal6_prev_drel.clear()
    self.seal6_conflict_until_ns.clear()

  def _seal6_suppress_conflicting_returns(self, now_ns: int):
    confirmed = [(slot, pt) for slot, pt in self.pts.items()
                 if slot in self.measured_slots and self.valid_cnt[slot] >= PERSIST.valid_cnt_on]
    for slot, pt in confirmed:
      if pt.vRel > -SEAL6.conflict_vrel_min:
        continue
      for other_slot, other in confirmed:
        if slot == other_slot:
          continue
        if (abs(pt.dRel - other.dRel) <= SEAL6.conflict_range_m and
            abs(pt.vRel - other.vRel) >= SEAL6.conflict_vrel_delta and
            abs(pt.yRel) >= abs(other.yRel) + SEAL6.conflict_lateral_delta_m and
            other.vRel >= -SEAL6.conflict_co_moving_vrel_max):
          self.seal6_conflict_until_ns[pt.trackId] = now_ns + SEAL6.conflict_hold_ns
          break

    for slot, pt in list(self.pts.items()):
      if self.seal6_conflict_until_ns.get(pt.trackId, 0) > now_ns:
        self.pts.pop(slot, None)
    self.seal6_conflict_until_ns = {tid: exp for tid, exp in self.seal6_conflict_until_ns.items() if exp > now_ns}

  def _seal6_reassociate_track_ids(self, previous_tracks: dict[int, tuple[int, float, float, float]]):
    if not self.pts:
      return

    dt = 1.0 / RADAR_FREQ_HZ
    candidates = []
    for old_slot, (track_id, old_d, old_y, old_v) in previous_tracks.items():
      d_gate = MATCH.d_gate(old_v)
      pred_d = old_d + old_v * dt
      for new_slot, pt in self.pts.items():
        if MATCH.ok(pred_d, pt.dRel, old_y, pt.yRel, old_v, pt.vRel, d_gate=d_gate):
          score = (abs(pred_d - pt.dRel) / d_gate + abs(old_y - pt.yRel) / MATCH.max_y + abs(old_v - pt.vRel) / MATCH.max_v
                   - (0.05 if old_slot == new_slot else 0.0))
          candidates.append((score, track_id, new_slot))

    matched_old, matched_new = set(), set()
    for _, track_id, new_slot in sorted(candidates):
      if track_id in matched_old or new_slot in matched_new:
        continue
      self.pts[new_slot].trackId = track_id
      self.slot_track_id[new_slot] = track_id
      self.track_history.pop(track_id, None)
      matched_old.add(track_id)
      matched_new.add(new_slot)

    old_ids = {state[0] for state in previous_tracks.values()}
    for track_id, old_d, old_y, old_v in previous_tracks.values():
      if track_id not in matched_old:
        self.track_history[track_id] = (old_d, old_y, old_v, 0)

    used_ids = set(matched_old)
    for slot, pt in sorted(self.pts.items()):
      if slot in matched_new:
        continue
      if pt.trackId in used_ids or pt.trackId in old_ids:
        pt.trackId = self.track_id
        self.track_id += 1
      used_ids.add(pt.trackId)
      self.slot_track_id[slot] = pt.trackId

  def _seal6_suppress_low_speed_side_returns(self, v_ego: float):
    if v_ego >= SEAL6.low_speed_v_ego_max:
      return
    centered = [
      (slot, pt) for slot, pt in self.pts.items()
      if slot in self.measured_slots and self.valid_cnt[slot] >= SEAL6.low_speed_close_valid_cnt and
      LEGACY.drel_min <= pt.dRel <= SEAL6.low_speed_close_drel and abs(pt.yRel) <= SEAL6.center_return_yrel_max
    ]
    if not centered:
      return
    for slot, pt in list(self.pts.items()):
      side = (slot in self.measured_slots and self.valid_cnt[slot] >= PERSIST.valid_cnt_on and
              LEGACY.drel_min <= pt.dRel < SEAL6.low_speed_close_drel and
              SEAL6.side_return_yrel_min <= abs(pt.yRel) <= SEAL6.low_speed_yrel_abs_max)
      if side and any(cs != slot and cpt.dRel >= pt.dRel + SEAL6.side_return_min_range_advantage for cs, cpt in centered):
        self._kill_slot(slot)

  def _find_matching_track_id(self, dRel, yRel, vRel):
    best_match_id = None
    best_distance = float("inf")
    for track_id, (hist_d, hist_y, hist_v, miss_frames) in self.track_history.items():
      if miss_frames > 8:
        continue
      pred_d = hist_d + hist_v * miss_frames / RADAR_FREQ_HZ
      # History rematch uses a fixed 2.5 m range gate, unlike slot reassociation.
      if not MATCH.ok(pred_d, dRel, hist_y, yRel, hist_v, vRel, d_gate=2.5):
        continue
      distance = abs(pred_d - dRel) * 2.0 + abs(hist_y - yRel) * 1.5 + abs(hist_v - vRel) * 0.3
      if distance < best_distance:
        best_distance = distance
        best_match_id = track_id
    return best_match_id

  def _alloc_track_id(self, slot, dRel=None, yRel=None, vRel=None):
    if slot in self.slot_track_id:
      track_id = self.slot_track_id[slot]
      self.track_history.pop(track_id, None)
      return track_id
    if dRel is not None and yRel is not None and vRel is not None:
      matched_id = self._find_matching_track_id(dRel, yRel, vRel)
      if matched_id is not None:
        self.slot_track_id[slot] = matched_id
        self.track_history.pop(matched_id, None)
        return matched_id
    self.slot_track_id[slot] = self.track_id
    self.track_id += 1
    return self.slot_track_id[slot]

  def _kill_slot(self, slot):
    if slot in self.pts:
      pt = self.pts[slot]
      self.track_history[pt.trackId] = (pt.dRel, pt.yRel, pt.vRel, 0)
      del self.pts[slot]
    self.slot_track_id.pop(slot, None)
    self.valid_cnt[slot] = 0
    self.miss_cnt[slot] = 0
    self.measured_slots.discard(slot)
    self.seal6_prev_drel.pop(slot, None)

  def _tick_track_history(self):
    stale = []
    for track_id, (hist_d, hist_y, hist_v, miss_frames) in list(self.track_history.items()):
      self.track_history[track_id] = (hist_d, hist_y, hist_v, miss_frames + 1)
      if miss_frames + 1 > self.MAX_HISTORY_FRAMES:
        stale.append(track_id)
    for track_id in stale:
      self.track_history.pop(track_id, None)

  def _smooth_keep_alive(self, pt, meas_ok: bool, plausible: bool, dRel: float, yRel: float, vRel: float):
    if meas_ok and plausible:
      alpha = 0.7
      pt.dRel = alpha * dRel + (1 - alpha) * pt.dRel
      pt.yRel = alpha * yRel + (1 - alpha) * pt.yRel
      pt.vRel = alpha * vRel + (1 - alpha) * pt.vRel

  def _update(self, updated_messages, v_ego: float = 0.0, a_ego: float = 0.0):
    ret = RadarData()
    self.measured_slots.clear()
    if not self.rcp.can_valid:
      ret.errors.canError = True

    for slot in range(self.radar_slot_count):
      message_slot, record_index, address = self._slot_layout(slot)
      msg = self.rcp.vl[f"RADAR_TRACK_{message_slot:02d}"]

      if self.seal6_radar and address not in updated_messages:
        self._kill_slot(slot)
        continue

      prev_drel = self.seal6_prev_drel.get(slot) if self.seal6_radar else None
      conf, meas_ok, dRel, yRel, vRel, aRel = self._read_track(msg, v_ego, a_ego, slot, record_index)

      if self.seal6_radar and meas_ok and self._seal6_low_speed_untrusted(slot, dRel, yRel, vRel, v_ego, prev_drel):
        self._kill_slot(slot)
        continue

      lateral_error, lateral_limit, valid_cnt_on = self._lateral_gate(dRel, yRel, v_ego)
      plausible = self._plausible(meas_ok, dRel, lateral_error, lateral_limit, vRel, aRel)

      conf_required = PERSIST.conf_on
      if abs(lateral_error) > 1.0:
        conf_required = max(PERSIST.conf_on, 0.85)
      good = plausible and conf >= conf_required

      if self.seal6_radar and not good:
        self._kill_slot(slot)
        continue

      if good:
        self.valid_cnt[slot] += 1
        self.miss_cnt[slot] = 0
      elif (not plausible) or conf <= PERSIST.conf_off or not meas_ok:
        self.miss_cnt[slot] += 1
      else:
        self.valid_cnt[slot] = max(self.valid_cnt[slot] - 1, 0)

      moving_away = self._track_moving_away(slot, dRel, lateral_error, lateral_limit, vRel, meas_ok, valid_cnt_on)
      publish = self.valid_cnt[slot] >= valid_cnt_on and not moving_away
      publish = publish and (good or not self.seal6_radar)
      keep_alive = slot in self.pts and not moving_away and self.miss_cnt[slot] <= PERSIST.miss_max

      if publish:
        if slot not in self.pts:
          self.pts[slot] = RadarData.RadarPoint()
          self.pts[slot].trackId = self._alloc_track_id(slot, dRel, yRel, vRel)
        else:
          self.track_history.pop(self.pts[slot].trackId, None)
        pt = self.pts[slot]
        self.measured_slots.add(slot)
        pt.dRel, pt.yRel, pt.vRel = dRel, yRel, vRel
      elif keep_alive:
        self._smooth_keep_alive(self.pts[slot], meas_ok, plausible, dRel, yRel, vRel)
      elif moving_away or self.miss_cnt[slot] > PERSIST.miss_max:
        self._kill_slot(slot)

    self._tick_track_history()
    if self.seal6_radar:
      self._seal6_suppress_low_speed_side_returns(v_ego)
    ret.points = list(self.pts.values())
    return ret