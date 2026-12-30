import os

from opendbc.car import structs
from opendbc.can import CANParser, relax_message_integrity
from opendbc.car import Bus, create_button_events
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.chery.values import (
  CAM_PARSER_MSGS,
  CANBUS,
  CAR,
  DBC,
  GEAR_MAP,
  ICAUR_BLINKER_LEFT,
  ICAUR_BLINKER_RIGHT,
  ICAUR_BRAKE_PRESSED,
  ICAUR_CAM_PARSER_MSGS,
  ICAUR_GAS_PRESSED,
  ICAUR_GEAR_MAP,
  ICAUR_PT_PARSER_MSGS,
  ICAUR_STEERING_PRESSED_MIN_COUNT,
  ICAUR_STEERING_PRESSED_TORQUE,
  J7_PETROL_PT_PARSER_MSGS,
  OMODA_BRAKE_PRESSURE_RAW_MAX,
  OMODA_BRAKE_PRESSURE_RAW_MIN,
  OMODA_CAM_PARSER_MSGS,
  OMODA_GEAR_MAP,
  OMODA_PT_PARSER_MSGS,
  PT_PARSER_MSGS,
  STEER_RELATED_INTERVENTION_DEG_MIN,
  TIGGO22_CAM_PARSER_MSGS,
  TIGGO22_LK_PARSER_BYPASS,
  TIGGO22_LK_PARSER_MSGS,
  TIGGO22_PT_PARSER_MSGS,
  FOLLOW_RAW_TO_PERSONALITY,
  JETOUR_CAM_PARSER_MSGS,
  JETOUR_FOLLOW_RAW_TO_PERSONALITY,
  JETOUR_PT_PARSER_MSGS,
  TIGGO_DISTANCE_BAR_TO_PERSONALITY,
)

try:
  from openpilot.common.params import Params
except (ImportError, ModuleNotFoundError):
  Params = None

ButtonType = structs.CarState.ButtonEvent.Type

# Camera HUD fields used for cruise/ADAS state (and Jaecoo HUD override TX when enabled).
_CAM_HUD_FIELDS = (
  "AEB", "CANCEL_CRUISE_UNCERTAIN", "GAS_RESUME_UNCERTAIN", "FOLLOW_DISTANCE",
  "NEW_SIGNAL_1", "PCW", "CRUISE_STATE", "GAS_OVERRIDE", "AEB_RELATED", "SET_SPEED",
  "HANDS_ON_WHEEL_STEER",
)
# Tiggo 2022-24: STEER_STATUS (0x307) fields copied from cam onto the PT spoof.
_CAM_STEER_STATUS_FIELDS = ("LKAS_AVAILABLE", "LKAS_AVAILABLE_2", "UNKNOWN", "ADAS_STATE")
_CAM_STEER_STATUS_DEFAULT = {"LKAS_AVAILABLE": 1, "LKAS_AVAILABLE_2": 0, "UNKNOWN": 0, "ADAS_STATE": 1}
JETOUR_PANDA_STOPPED_KPH = 1.0


def _jetour_panda_stopped(wheel_speeds) -> bool:
  return wheel_speeds["WHEEL_FL"] < JETOUR_PANDA_STOPPED_KPH and wheel_speeds["WHEEL_FR"] < JETOUR_PANDA_STOPPED_KPH


class _T1SteeringOverride:
  """Blend toward the driver using LKAS_INFO torque and release on firm input."""

  BLEND_RANGE = (130.0, 230.0)
  MAX_BLEND = 0.85
  RELEASE_TORQUE = 350.0
  RELEASE_JERK_TORQUE = 150.0
  RESUME_TORQUE = 110.0
  RESUME_DELAY = 0.3
  BLEND_RETURN_TIME = 0.8
  TAU = 0.10

  def __init__(self, dt=0.01):
    self.dt = dt
    self.enabled = os.path.exists("/data/t1_curvas_activo")
    self.filtered_torque = 0.0
    self.blend = 0.0
    self.released = False
    self.low_torque_time = 0.0

  def update(self, torque, jerk):
    """Return the steering release flag and driver blend fraction."""
    self.filtered_torque += (torque - self.filtered_torque) * self.dt / (self.TAU + self.dt)
    a = abs(self.filtered_torque)
    if a > self.RELEASE_TORQUE or (jerk and a > self.RELEASE_JERK_TORQUE):
      self.released, self.low_torque_time = True, 0.0
    elif self.released:
      self.low_torque_time = self.low_torque_time + self.dt if a < self.RESUME_TORQUE and not jerk else 0.0
      if self.low_torque_time >= self.RESUME_DELAY:
        self.released = False
    d, h = self.BLEND_RANGE
    w = 1.0 if self.released else self.MAX_BLEND * min(max((a - d) / (h - d), 0.0), 1.0)
    self.blend = max(w, self.blend - self.dt / self.BLEND_RETURN_TIME)
    return self.released, self.blend


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.prev_icc = False
    self.prev_cruise = False
    self.prev_angle = 0.0
    self.t1_press_cnt = 0
    self.t1_driver_over = False
    self.t1_steering_override = _T1SteeringOverride()
    self.t1_steering_blend = 0.0
    self.t1_acc_mode = 0
    self.t1_3a2 = []
    self.t1_fa = None
    self.t1_pt107 = None
    self.t1_pt160 = None
    self.t1_pt_ts = [0, 0]
    self.t1_pt_stale_frames = [99, 99]
    self.jetour_panda_stopped = False
    # Exposed to CarController:
    self.pcm_button_counter = 0
    self.lkas_info_steer_related = 0.0
    self.lkas_info_raw = {"MAIN_TORQUE": 0.0, "LKAS_ENABLE": 0.0, "STEER_RELATED": 0.0, "T1_BIT13": 0.0, "T1_BITS12_11": 3.0}
    self.t1_cam_adas_state = 0
    self.steer_related_intervention = False
    self.cam_hud = {f: 0 for f in _CAM_HUD_FIELDS}
    self.cam_steer_status = dict(_CAM_STEER_STATUS_DEFAULT)
    # Live EPS snapshot — used by CarController to rebuild EPS on bus 2 byte-identical
    # to stock (panda blocks native fwd while our spoof loop is active).
    self.eps_steering_angle = 0.0
    self.eps_driver_torque = 0
    self.eps_counter = 0
    self.cruise_state = 1  # HUD CRUISE_STATE: 3=ENABLE 2=READY 1=IDLE
    # Tiggo 2022-24: TIGGO_8_ACC_ENABLE (0x3A5) flickers low at standstill while ACC still holds.
    self.tiggo22_cruise_latched = False
    self._gap_personality = None
    self._params = Params() if Params is not None else None

  def update(self, can_parsers):
    cp, cam = can_parsers[Bus.pt], can_parsers[Bus.cam]
    ret = structs.CarState.new_message()
    omoda = self.CP.carFingerprint == CAR.CHERY_OMODA_5
    icaur = self.CP.carFingerprint == CAR.CHERY_ICAUR_03
    tiggo22 = self.CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024
    j7_petrol = self.CP.carFingerprint == CAR.CHERY_JAECOO_J7_PETROL
    jetour = self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV
    steer_related_steer = icaur or tiggo22

    # --- Wheels / pedals / gear ---
    if icaur:
      ws_a = cp.vl["ICAUR_WHEELSPEED_A"]
      ws_b = cp.vl["ICAUR_WHEELSPEED_B"]
      # DBC signals are already m/s — do not apply KPH_TO_MS.
      self.parse_wheel_speeds(
        ret,
        ws_a["WHEEL_FL"], ws_a["WHEEL_FR"],
        ws_b["WHEEL_BL"], ws_b["WHEEL_BR"],
        unit=1.0,
      )
    else:
      self.parse_wheel_speeds(
        ret, cp.vl["WHEELSPEED_2"]["WHEEL_FL"], cp.vl["WHEELSPEED_2"]["WHEEL_FR"],
        cp.vl["WHEELSPEED_1"]["WHEEL_BL"], cp.vl["WHEELSPEED_1"]["WHEEL_BR"],
      )
      if jetour:
        self.jetour_panda_stopped = _jetour_panda_stopped(cp.vl["WHEELSPEED_2"])
    ret.vEgoCluster = ret.vEgo
    ret.standstill = ret.vEgoRaw < 0.01

    if steer_related_steer:
      steer = cp.vl["STEER_RELATED"]
      ret.steeringAngleDeg = max(-450.0, min(450.0, float(steer["STEERING_ANGLE"])))
      ret.steeringTorque = float(steer["DRIVER_TORQUE"])
      steer_dir = 1 if ret.steeringAngleDeg >= self.prev_angle else -1
      self.prev_angle = ret.steeringAngleDeg
      ret.steeringTorqueEps = ret.steeringTorque * steer_dir
      if icaur:
        ret.steeringPressed = self.update_steering_pressed(
          abs(ret.steeringTorque) >= ICAUR_STEERING_PRESSED_TORQUE,
          ICAUR_STEERING_PRESSED_MIN_COUNT,
        )
      else:
        ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 5, 5)
      self.eps_steering_angle = ret.steeringAngleDeg
      self.eps_driver_torque = int(steer["DRIVER_TORQUE"])
      self.eps_counter = int(steer["COUNTER"])

      if icaur:
        brake = max(0.0, min(float(cp.vl["ICAUR_BRAKE"]["BRAKE_PRESSURE"]), 1.0))
        ret.brakePressed = brake >= ICAUR_BRAKE_PRESSED
        ret.gasPressed = cp.vl["ICAUR_GAS"]["GAS_PEDAL_PRESSURE"] >= ICAUR_GAS_PRESSED
        ret.gearShifter = self.parse_gear_shifter(
          ICAUR_GEAR_MAP.get(int(cp.vl["ICAUR_TRANSMISSION"]["GEAR"]))
        )
      else:
        ret.gasPressed = cp.vl["GAS"]["GAS_PEDAL_PRESSURE"] > 0.01
    else:
      eps = cp.vl["EPS"]
      ret.steeringAngleDeg = float(eps["STEERING_ANGLE"])
      ret.steeringTorque = eps["DRIVER_TORQUE"]
      if jetour:
        ret.steeringTorque = -abs(ret.steeringTorque) if int(cp.vl["LKAS_INFO"]["T1_BIT13"]) else abs(ret.steeringTorque)
        self.t1_press_cnt = self.t1_press_cnt + 1 if abs(ret.steeringTorque) > 5 else 0
        self.t1_driver_over = (abs(ret.steeringTorque) > 12 and self.t1_press_cnt >= 5) or self.t1_press_cnt >= 30
        if self.t1_steering_override.enabled:
          li = cp.vl["LKAS_INFO"]
          torque = float(li["MAIN_TORQUE"]) * (-1.0 if int(li["T1_BIT13"]) else 1.0)
          self.t1_driver_over, self.t1_steering_blend = self.t1_steering_override.update(torque, self.t1_driver_over)
      self.eps_steering_angle = float(eps["STEERING_ANGLE"])
      self.eps_driver_torque = int(eps["DRIVER_TORQUE"])
      self.eps_counter = int(eps["COUNTER"])
      steer_dir = 1 if ret.steeringAngleDeg >= self.prev_angle else -1
      self.prev_angle = ret.steeringAngleDeg
      ret.steeringTorqueEps = ret.steeringTorque * steer_dir
      ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 5, 5)
      ret.gasPressed = cp.vl["GAS"]["GAS_PEDAL_PRESSURE"] > 0.01
    if omoda or tiggo22 or j7_petrol:
      raw = int(cp.vl["OMODA_BRAKE"]["BRAKE_PRESSURE"] / 0.0188679)
      if raw <= OMODA_BRAKE_PRESSURE_RAW_MAX:
        ret.brakePressed = raw > OMODA_BRAKE_PRESSURE_RAW_MIN
      else:
        ret.brakePressed = False
      ret.gearShifter = self.parse_gear_shifter(OMODA_GEAR_MAP.get(int(cp.vl["OMODA_TRANSMISSION"]["GEAR"])))
    elif not icaur:
      ret.brakePressed = cp.vl["BRAKE_PEDAL"]["BRAKE_PRESSURE"] > 0.01
      ret.gearShifter = self.parse_gear_shifter(GEAR_MAP.get(int(cp.vl["TRANSMISSION"]["GEAR"])))

    # --- Body / stalk ---
    if icaur:
      blink = int(cp.vl["ICAUR_STALK"]["BLINKER"])
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(
        3, blink in ICAUR_BLINKER_LEFT, blink in ICAUR_BLINKER_RIGHT,
      )
      # Door / seatbelt / generic toggle not reverse-engineered yet.
      ret.doorOpen = False
      ret.genericToggle = False
      ret.seatbeltUnlatched = False
    else:
      stalk = cp.vl["STALK"]
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(
        3, stalk["LEFT_BLINKER"], stalk["RIGHT_BLINKER"],
      )
      ret.doorOpen = bool(int(stalk["PAYLOAD391_B3"]) & 1)
      ret.genericToggle = bool(stalk["GENERIC_TOGGLE"])
      ret.seatbeltUnlatched = bool(
        cp.vl["SEATBELT_287"]["DRIVER_UNBUCKLED"] or cp.vl["SEATBELT_430"]["DRIVER_UNBUCKLED"]
      )
    ret.espDisabled = False

    # --- Cruise / HUD ---
    if tiggo22:
      # Tiggo 2022-24 HUD (0x387) is a different layout; use the dedicated meter (0x305).
      meter = cp.vl["TIGGO8PRO_2022_METER"]
      set_kph = float(meter["SET_SPEED"])
      distance_bar = int(meter["DISTANCE_BAR"])
      gap_personality = TIGGO_DISTANCE_BAR_TO_PERSONALITY.get(distance_bar)
      acc_enable_raw = bool(cp.vl["LKA_STATUS"]["TIGGO_8_ACC_ENABLE"])
      acc_off_meter = distance_bar == 3  # raw 3 = ACC off on cluster
      pcm = cp.vl["PCM_BUTTONS"]
      icc_cancel = bool(pcm["ICC_TOGGLE"]) and not self.prev_icc
      # Hold cruise enabled through standstill ACC-enable flicker; clear on real driver/PCM cancel.
      real_disengage = ret.brakePressed or acc_off_meter or set_kph <= 0 or icc_cancel
      if acc_enable_raw:
        self.tiggo22_cruise_latched = True
      elif real_disengage:
        self.tiggo22_cruise_latched = False
      elif ret.standstill and self.tiggo22_cruise_latched and set_kph > 0 and not acc_off_meter:
        pass  # keep latched — stock ACC still holding set speed at standstill
      else:
        self.tiggo22_cruise_latched = acc_enable_raw
      cruise_enabled = self.tiggo22_cruise_latched
      self.cruise_state = 3 if cruise_enabled else 1
      ret.stockAeb = False
      ret.stockFcw = False
      ss_state = can_parsers[Bus.alt].message_states.get(0x307)
      if ss_state is not None and ss_state.first_seen_nanos:
        ss = can_parsers[Bus.alt].vl["STEER_STATUS"]
        self.cam_steer_status = {f: int(ss[f]) for f in _CAM_STEER_STATUS_FIELDS}
    else:
      hud = cp.vl["HUD"] if omoda else cam.vl["HUD"]
      self.cam_hud = {f: hud[f] for f in _CAM_HUD_FIELDS}
      ret.stockAeb = bool(hud["AEB"])
      ret.stockFcw = bool(hud["PCW"])
      set_kph = float(hud["SET_SPEED"])
      self.cruise_state = int(hud["CRUISE_STATE"])
      distance_raw = int(hud["FOLLOW_DISTANCE"])
      if jetour:
        self.t1_acc_mode = self.cruise_state | (int(hud["GAS_OVERRIDE"]) << 2)
        if self.t1_acc_mode in (5, 6, 7):
          self.cruise_state = 3
        gap_personality = JETOUR_FOLLOW_RAW_TO_PERSONALITY.get(distance_raw)
      else:
        gap_personality = FOLLOW_RAW_TO_PERSONALITY.get(distance_raw)

    if self._params is not None and gap_personality is not None and gap_personality != self._gap_personality:
      self._params.put("LongitudinalPersonality", gap_personality)
      self._gap_personality = gap_personality

    ret.cruiseState.available = True
    if tiggo22:
      ret.cruiseState.enabled = cruise_enabled
    else:
      ret.cruiseState.enabled = self.cruise_state == 3
    ret.cruiseState.speed = ret.cruiseState.speedCluster = set_kph * CV.KPH_TO_MS if set_kph > 0 else 0.0
    ret.cruiseState.standstill = ret.standstill and ret.cruiseState.enabled
    ret.cruiseState.nonAdaptive = False

    # --- PCM buttons ---
    if icaur:
      self.pcm_button_counter = 0
      ret.buttonEvents = []
    else:
      pcm = cp.vl["PCM_BUTTONS"]
      self.pcm_button_counter = int(pcm["COUNTER"])
      icc, cruise_btn = bool(pcm["ICC_TOGGLE"]), bool(pcm["CRUISE_BUTTON"])
      ret.buttonEvents = (
        create_button_events(icc, self.prev_icc, {1: ButtonType.altButton2}) +
        create_button_events(cruise_btn, self.prev_cruise, {1: ButtonType.mainCruise})
      )
      self.prev_icc, self.prev_cruise = icc, cruise_btn

    # --- ADAS / LKAS state used by CarController ---
    self.lkas_info_steer_related = float(cp.vl["LKAS_INFO"]["STEER_RELATED"])
    # Jaecoo: STEER_RELATED angle raw>=36000 is a status code (decoded ≈342.7°), not road angle.
    # iCaur/Tiggo22: same bits are real degrees — rely on DRIVER_TORQUE via steeringPressed instead.
    self.steer_related_intervention = (
      False if (steer_related_steer or jetour) else
      float(cp.vl["STEER_RELATED"]["STEERING_ANGLE"]) >= STEER_RELATED_INTERVENTION_DEG_MIN
    )
    li = cp.vl["LKAS_INFO"]
    self.lkas_info_raw = {k: float(li[k]) for k in ("MAIN_TORQUE", "LKAS_ENABLE", "STEER_RELATED", "T1_BIT13", "T1_BITS12_11")}
    if jetour:
      for i, (name, addr, length) in enumerate((("T1_PT_107", 0x107, 32), ("T1_PT_160", 0x160, 8))):
        ts = cp.ts_nanos[addr]["B0"]
        self.t1_pt_stale_frames[i] = 0 if ts != self.t1_pt_ts[i] and ts > 0 else self.t1_pt_stale_frames[i] + 1
        self.t1_pt_ts[i] = ts
        values = [int(cp.vl[name][f"B{j}"]) for j in range(length)] if self.t1_pt_stale_frames[i] < 5 else None
        if i == 0:
          self.t1_pt107 = values
        else:
          self.t1_pt160 = values
      gas = cp.vl["GAS"]
      self.t1_fa = (int(gas["T1_FA_B0"]), int(gas["T1_FA_B1"]), int(gas["T1_FA_B4"]), int(gas["T1_FA_B5"]), int(gas["T1_FA_CNT"]))
      steer_state = cam.message_states.get(0x307)
      if steer_state is not None and steer_state.first_seen_nanos:
        self.t1_cam_adas_state = int(cam.vl["STEER_STATUS"]["ADAS_STATE"])
      all_3a2 = cam.vl_all["T1_ACC_3A2"]
      n = min(len(all_3a2[f"B{i}"]) for i in range(8))
      self.t1_3a2 = [bytes(int(all_3a2[f"B{i}"][j]) & 0xFF for i in range(8)) for j in range(n)]

    return ret

  @staticmethod
  def get_can_parsers(CP):
    parsers = {Bus.pt: CarState.get_can_parser(CP), Bus.cam: CarState.get_cam_can_parser(CP)}
    if CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024:
      parsers[Bus.alt] = CarState.get_tiggo22_lk_parser(CP)
    return parsers

  @staticmethod
  def get_can_parser(CP):
    if CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      msgs = JETOUR_PT_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_OMODA_5:
      msgs = OMODA_PT_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_ICAUR_03:
      msgs = ICAUR_PT_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024:
      msgs = TIGGO22_PT_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_JAECOO_J7_PETROL:
      msgs = J7_PETROL_PT_PARSER_MSGS
    else:
      msgs = PT_PARSER_MSGS
    parser = CANParser(DBC[CP.carFingerprint]["pt"], msgs, CANBUS.main_bus)
    if CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      parser.message_states[0x360].ignore_alive = True
    return parser

  @staticmethod
  def get_cam_can_parser(CP):
    if CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      parser = CANParser(DBC[CP.carFingerprint]["pt"], JETOUR_CAM_PARSER_MSGS, CANBUS.cam_bus)
      parser.message_states[0x307].ignore_counter = True
      parser.message_states[0x307].ignore_checksum = True
      return parser
    if CP.carFingerprint == CAR.CHERY_OMODA_5:
      msgs = OMODA_CAM_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_ICAUR_03:
      msgs = ICAUR_CAM_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024:
      return CANParser(DBC[CP.carFingerprint]["pt"], TIGGO22_CAM_PARSER_MSGS, CANBUS.tiggo22_cam_bus)
    else:
      msgs = CAM_PARSER_MSGS
    return CANParser(DBC[CP.carFingerprint]["pt"], msgs, CANBUS.cam_bus)

  @staticmethod
  def get_tiggo22_lk_parser(CP):
    parser = CANParser(DBC[CP.carFingerprint]["pt"], TIGGO22_LK_PARSER_MSGS, CANBUS.tiggo22_lk_bus)
    relax_message_integrity(parser, TIGGO22_LK_PARSER_BYPASS)
    return parser
