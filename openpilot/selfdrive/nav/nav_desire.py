from __future__ import annotations
import json
import math
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from numpy import interp

_last_logged_nav_desire: str | None = None
_last_logged_nav_gate: tuple | None = None

LaneChangeDirection = log.LaneChangeDirection
TURN_IMMINENT_V = [0.0, 5.0, 10.0]
TURN_IMMINENT_D = [20.0, 25.0, 30.0]
KEEP_IMMINENT_V = [0.0, 15.0, 30.0]
KEEP_IMMINENT_D = [25.0, 90.0, 160.0]
AMBIGUOUS_SPLIT_SCALE = 0.6
LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS


def _number(value, default: float = 0.0) -> float:
  try: parsed = float(value)
  except (TypeError, ValueError, OverflowError): return default
  return parsed if math.isfinite(parsed) else default


def _load_state() -> dict:
  try: state = json.loads(Params().get("NavInstructionState") or "")
  except (TypeError, ValueError, json.JSONDecodeError): return {}
  return state if isinstance(state, dict) else {}


def _effective_modifier(state: dict, v_ego: float, maneuver_distance: float) -> str:
  modifier = str(state.get("maneuverModifier") or "")
  mtype = str(state.get("maneuverType") or "").lower()
  if mtype in ("off ramp", "fork") and any(x in modifier.lower() for x in ("left", "right")):
    keep_dist = float(interp(v_ego, KEEP_IMMINENT_V, KEEP_IMMINENT_D))
    same_side_lanes = int(_number(state.get("sameSideLaneCount")))
    lane_count = int(_number(state.get("laneCount")))
    if (same_side_lanes > 1 and
        (lane_count == 0 or lane_count - same_side_lanes <= 2)):
      keep_dist *= AMBIGUOUS_SPLIT_SCALE
    if maneuver_distance > keep_dist: return ""
    if state.get("activeLaneAtRoadEdge") and state.get("hasSharedSameSideLane"): return ""
    active = str(state.get("activeLaneDirection") or "")
    if active in ("slightLeft", "left"): return "slightLeft"
    if active in ("slightRight", "right"): return "slightRight"
    if active == "straight": return ""
    return ""
  return modifier



def _log_nav_desire(desire: log.Desire, *, modifier: str = "", maneuver_distance: float = 0.0, v_ego: float = 0.0) -> None:
  global _last_logged_nav_desire
  name = desire if isinstance(desire, str) else str(desire).split(".")[-1]
  if name == _last_logged_nav_desire:
    return
  if name != "none":
    cloudlog.warning(
      f"nav_desire active={name} modifier={modifier} dist_m={maneuver_distance:.0f} v_ego={v_ego:.1f}"
    )
  elif _last_logged_nav_desire:
    cloudlog.warning(f"nav_desire cleared was={_last_logged_nav_desire}")
  _last_logged_nav_desire = None if name == "none" else name


def _log_nav_gate(modifier: str, reason: str, carstate, lateral_active: bool, maneuver_distance: float) -> None:
  global _last_logged_nav_gate
  key = (modifier, reason, bool(lateral_active), bool(carstate.leftBlinker), bool(carstate.rightBlinker),
         bool(carstate.leftBlindspot), bool(carstate.rightBlindspot), bool(carstate.steeringPressed),
         bool(carstate.standstill), round(_number(carstate.vEgo), 1))
  if key == _last_logged_nav_gate:
    return
  _last_logged_nav_gate = key
  cloudlog.warning(
    f"nav_gate modifier={modifier or 'none'} reason={reason} dist_m={_number(maneuver_distance):.0f} "
    f"v_ego={_number(carstate.vEgo):.1f} blinkers={int(bool(carstate.leftBlinker))}/"
    f"{int(bool(carstate.rightBlinker))} blindspots={int(bool(carstate.leftBlindspot))}/"
    f"{int(bool(carstate.rightBlindspot))} steering={int(bool(carstate.steeringPressed))} "
    f"standstill={int(bool(carstate.standstill))} lateral={int(bool(lateral_active))}"
  )


def _nav_context(carstate, lateral_active: bool):
  params = Params()
  if not params.get_bool("NavDesiresAllowed") or not lateral_active:
    return None
  if not (state := _load_state()).get("valid"):
    return None
  maneuver_distance = _number(state.get("maneuverDistance"))
  modifier = _effective_modifier(state, carstate.vEgo, maneuver_distance)
  if not modifier:
    return None
  return state, modifier, maneuver_distance


def navigation_suppresses_alc(carstate, lateral_active: bool) -> bool:
  """Block ALC while nav has an imminent maneuver so ALC cannot fight nav."""
  ctx = _nav_context(carstate, lateral_active)
  if ctx is None:
    return False
  _state, modifier, maneuver_distance = ctx
  if modifier in ("left", "sharpLeft", "right", "sharpRight"):
    turn_left = "left" in modifier.lower()
    same_side_blinker = carstate.leftBlinker if turn_left else carstate.rightBlinker
    opposite_blinker = carstate.rightBlinker if turn_left else carstate.leftBlinker
    blindspot = carstate.leftBlindspot if turn_left else carstate.rightBlindspot
    if (not same_side_blinker or opposite_blinker or blindspot or
        carstate.standstill or carstate.vEgo >= LANE_CHANGE_SPEED_MIN):
      return False
    return maneuver_distance <= float(interp(carstate.vEgo, TURN_IMMINENT_V, TURN_IMMINENT_D))
  if modifier == "slightLeft":
    if not Params().get_bool("NavLanePositioningAllowed"):
      return False
    return carstate.leftBlinker and not carstate.rightBlinker
  if modifier == "slightRight":
    if not Params().get_bool("NavLanePositioningAllowed"):
      return False
    return carstate.rightBlinker and not carstate.leftBlinker
  return False


def navigation_desire(carstate, lateral_active: bool) -> log.Desire:
  params = Params()
  ctx = _nav_context(carstate, lateral_active)
  if ctx is None:
    _log_nav_gate("", "unavailable", carstate, lateral_active, 0.0)
    _log_nav_desire(log.Desire.none)
    return log.Desire.none
  state, modifier, maneuver_distance = ctx

  lane_pos = params.get_bool("NavLanePositioningAllowed")
  if modifier == "slightLeft":
    if not lane_pos:
      _log_nav_gate(modifier, "lane_positioning_disabled", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if carstate.rightBlinker or carstate.leftBlindspot:
      _log_nav_gate(modifier, "lane_position_safety", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if carstate.steeringPressed and carstate.steeringTorque > 0:
      _log_nav_desire(log.Desire.keepLeft, modifier=modifier, maneuver_distance=maneuver_distance, v_ego=carstate.vEgo)
      return log.Desire.keepLeft
    _log_nav_gate(modifier, "steering_confirmation", carstate, lateral_active, maneuver_distance)
    _log_nav_desire(log.Desire.none)
    return log.Desire.none
  if modifier == "slightRight":
    if not lane_pos:
      _log_nav_gate(modifier, "lane_positioning_disabled", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if carstate.leftBlinker or carstate.rightBlindspot:
      _log_nav_gate(modifier, "lane_position_safety", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if carstate.steeringPressed and carstate.steeringTorque < 0:
      _log_nav_desire(log.Desire.keepRight, modifier=modifier, maneuver_distance=maneuver_distance, v_ego=carstate.vEgo)
      return log.Desire.keepRight
    _log_nav_gate(modifier, "steering_confirmation", carstate, lateral_active, maneuver_distance)
    _log_nav_desire(log.Desire.none)
    return log.Desire.none
  if modifier in ("left", "sharpLeft"):
    if (not carstate.leftBlinker or carstate.rightBlinker or carstate.leftBlindspot or carstate.standstill):
      _log_nav_gate(modifier, "turn_safety", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if carstate.vEgo >= LANE_CHANGE_SPEED_MIN:
      _log_nav_gate(modifier, "speed", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if maneuver_distance <= float(interp(carstate.vEgo, TURN_IMMINENT_V, TURN_IMMINENT_D)):
      _log_nav_desire(log.Desire.turnLeft, modifier=modifier, maneuver_distance=maneuver_distance, v_ego=carstate.vEgo)
      return log.Desire.turnLeft
    _log_nav_gate(modifier, "not_imminent", carstate, lateral_active, maneuver_distance)
  if modifier in ("right", "sharpRight"):
    if (not carstate.rightBlinker or carstate.leftBlinker or carstate.rightBlindspot or carstate.standstill):
      _log_nav_gate(modifier, "turn_safety", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if carstate.vEgo >= LANE_CHANGE_SPEED_MIN:
      _log_nav_gate(modifier, "speed", carstate, lateral_active, maneuver_distance)
      _log_nav_desire(log.Desire.none)
      return log.Desire.none
    if maneuver_distance <= float(interp(carstate.vEgo, TURN_IMMINENT_V, TURN_IMMINENT_D)):
      _log_nav_desire(log.Desire.turnRight, modifier=modifier, maneuver_distance=maneuver_distance, v_ego=carstate.vEgo)
      return log.Desire.turnRight
    _log_nav_gate(modifier, "not_imminent", carstate, lateral_active, maneuver_distance)
  _log_nav_desire(log.Desire.none)
  return log.Desire.none
