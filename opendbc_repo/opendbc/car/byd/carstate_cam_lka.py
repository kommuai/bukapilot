from opendbc.car import structs
import math
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.byd.cam_lka_can import pack_lkas_hud_status_passthrough
from opendbc.car.interfaces import CarStateBase
from opendbc.car.byd.values import (
  Params, BYD_PERSONALITY_DISTANCE_VALUES, step_byd_distance_personality, update_byd_distance_personality,
  DBC, CANBUS, HUD_MULTIPLIER, CAR, BYD_OP_LONG_PLATFORMS, BYD_CAM_BUS_ACC_PLATFORMS,
  BYD_SEAL6_STYLE_ACC_AVAILABLE_PLATFORMS,
)


SEALION8_MAX_WHEEL_SPEED_KPH = 300.0

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint]["pt"])
    self.shifter_values = can_define.dv["DRIVE_STATE"]["GEAR"]
    self.is_sealion8_dmi = CP.carFingerprint == CAR.BYD_SEALION8_DMI

    self.is_cruise_latch = False
    self.prev_angle = 0
    self.lss_state = 0
    self.lss_alert = 0
    self.tsr = 0
    self.ahb = 0
    self.passthrough = 0
    self.lka_on = 0
    self.HMA = 0
    self.pt2 = 0
    self.pt3 = 0
    self.pt4 = 0
    self.pt5 = 0
    self.lkas_hud_status_passthrough = 0
    self.lkas_rdy_btn = False
    self.op_long = True
    self.distance_val = 0
    self.distance_button_authoritative = False
    self.prev_inc_distance_btn = False
    self.prev_dec_distance_btn = False
    self.params = Params()
    self.cruise_standstill = False
    self.standstill_wait = False
    self.sng_pcm_idle = None

  def _select_long_parser(self, cp, cp_cam):
    self.op_long = self.CP.carFingerprint in BYD_OP_LONG_PLATFORMS
    if self.CP.carFingerprint in BYD_CAM_BUS_ACC_PLATFORMS:
      return cp_cam
    return cp

  def update(self, can_parsers):
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState.new_message()
    ret.buttonEvents = []

    self.tsr = cp_cam.vl["LKAS_HUD_ADAS"]["TSR"]
    self.lka_on = cp_cam.vl["LKAS_HUD_ADAS"]["STEER_ACTIVE_ACTIVE_LOW"]

    self.lkas_rdy_btn = (pcm := cp.vl["PCM_BUTTONS"])["LKAS_ON_BTN"]
    self.res_btn = bool(pcm["RES_BTN"] and (pcm["SET_BTN"] or self.CP.carFingerprint in BYD_OP_LONG_PLATFORMS))
    self.abh = cp_cam.vl["LKAS_HUD_ADAS"]["SET_ME_XFF"]
    self.passthrough = cp_cam.vl["LKAS_HUD_ADAS"]["TSR_STATUS"]
    self.HMA = cp_cam.vl["LKAS_HUD_ADAS"]["HMA"]
    self.pt2 = cp_cam.vl["LKAS_HUD_ADAS"]["PT2"]
    self.pt3 = cp_cam.vl["LKAS_HUD_ADAS"]["PT3"]
    self.pt4 = cp_cam.vl["LKAS_HUD_ADAS"]["PT4"]
    self.pt5 = cp_cam.vl["LKAS_HUD_ADAS"]["PT5"]
    self.lkas_hud_status_passthrough = pack_lkas_hud_status_passthrough(self.abh, self.passthrough)
    self.lkas_healthy = bool(cp_cam.vl["STEERING_MODULE_ADAS"]["EPS_OK"])

    ret.brakeHoldActive = False

    parser_alt = self._select_long_parser(cp, cp_cam)

    wheel_speed_msg = "WHEEL_SPEED_ALT" if self.is_sealion8_dmi else "WHEEL_SPEED"
    wheel_speeds = [
      cp.vl[wheel_speed_msg]["WHEELSPEED_FL"],
      cp.vl[wheel_speed_msg]["WHEELSPEED_FR"],
      cp.vl[wheel_speed_msg]["WHEELSPEED_BL"],
      cp.vl[wheel_speed_msg]["WHEELSPEED_BR"],
    ]
    if self.is_sealion8_dmi:
      valid_wheel_speeds = [
        speed for speed in wheel_speeds
        if math.isfinite(speed) and 0.0 <= speed <= SEALION8_MAX_WHEEL_SPEED_KPH
      ]
      wheel_speed = sum(valid_wheel_speeds) / len(valid_wheel_speeds) if valid_wheel_speeds else 0.0
      wheel_speeds = [wheel_speed] * 4
    self.parse_wheel_speeds(ret, *wheel_speeds)
    ret.vEgoCluster = ret.vEgo * HUD_MULTIPLIER
    # Panda uses the wheel speed before wheelSpeedFactor is applied.
    ret.standstill = ret.vEgoRaw < 0.01 * self.CP.wheelSpeedFactor

    can_gear = int(cp.vl["DRIVE_STATE"]["GEAR"])

    ret.doorOpen = any([
      cp.vl["METER_CLUSTER"]["BACK_LEFT_DOOR"],
      cp.vl["METER_CLUSTER"]["FRONT_LEFT_DOOR"],
      cp.vl["METER_CLUSTER"]["BACK_RIGHT_DOOR"],
      cp.vl["METER_CLUSTER"]["FRONT_RIGHT_DOOR"],
    ])
    ret.seatbeltUnlatched = cp.vl["METER_CLUSTER"]["SEATBELT_DRIVER"] == 0

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    if ret.doorOpen or ret.seatbeltUnlatched or ret.brakeHoldActive:
      self.is_cruise_latch = False

    ret.gasPressed = cp.vl["PEDAL"]["GAS_PEDAL"] >= 0.01

    brake_pedal = cp.vl["PEDAL"]["BRAKE_PEDAL"]
    ret.brakePressed = bool(cp.vl["DRIVE_STATE"]["BRAKE_PRESSED"]) or brake_pedal > 0.01
    if self.is_sealion8_dmi:
      ret.parkingBrake = bool(cp.vl["STALKS"]["EPB_ACTIVE"])
      ret.yawRate = cp.vl["YAW_SENSOR"]["YAW_RATE"]
      ret.aEgo = cp.vl["ACCEL_SENSOR"]["LONGITUDE"]
      if cp.ts_nanos["IPB"]["BRAKE_PRESSED"]:
        ret.brakePressed |= bool(cp.vl["IPB"]["BRAKE_PRESSED"])
      if cp.ts_nanos["PEDAL_PRESSED"]["PEDAL_PRESSED_ACTIVE_LOW"]:
        ret.brakePressed |= not bool(cp.vl["PEDAL_PRESSED"]["PEDAL_PRESSED_ACTIVE_LOW"])

    ret.steeringAngleDeg = cp.vl["STEER_MODULE_2"]["STEER_ANGLE_2"]
    steer_dir = 1 if (ret.steeringAngleDeg - self.prev_angle >= 0) else -1
    self.prev_angle = ret.steeringAngleDeg
    ret.steeringTorque = cp.vl["STEERING_TORQUE"]["MAIN_TORQUE"]
    driver_eps_torque = cp.vl["STEER_MODULE_2"]["DRIVER_EPS_TORQUE"]
    if self.is_sealion8_dmi:
      ret.steeringPressed = False
    else:
      ret.steeringTorqueEps = driver_eps_torque * steer_dir
      ret.steeringPressed = bool(abs(ret.steeringTorqueEps) > 6)

    ret.stockAeb = False
    ret.stockFcw = False
    if self.is_sealion8_dmi:
      ret.stockLkas = bool(cp_cam.vl["LKAS_HUD_ADAS"]["LKAS_ENABLED"])
      ret.stockAeb = bool(parser_alt.vl["ACC_HUD_ADAS"]["AEB"])
      ret.stockFcw = bool(parser_alt.vl["ACC_HUD_ADAS"]["FCW"])
    hud_acc_on1 = bool(parser_alt.vl["ACC_HUD_ADAS"]["ACC_ON1"])
    hud_acc_ctrl = bool(parser_alt.vl["ACC_HUD_ADAS"]["ACC_CONTROLLABLE_AND_ON"])
    ret.cruiseState.available = hud_acc_on1 or hud_acc_ctrl
    if self.CP.carFingerprint in BYD_SEAL6_STYLE_ACC_AVAILABLE_PLATFORMS:
      ret.cruiseState.available |= bool(parser_alt.vl["ACC_HUD_ADAS"]["ACC_ON2"])
    if self.CP.carFingerprint == CAR.BYD_ATTO3_ULTRA:
      cruise_state = int(parser_alt.vl["ACC_HUD_ADAS"]["CRUISE_STATE"])
      ret.cruiseState.available |= cruise_state in (2, 3, 4, 5, 6, 7)

    hud_distance_val = int(parser_alt.vl["ACC_HUD_ADAS"]["SET_DISTANCE"])
    notify = int(parser_alt.vl["ACC_HUD_ADAS"]["NOTIFY"])
    if self.CP.carFingerprint == CAR.BYD_SEAL6:
      # Use the HUD gap as the selected personality. A gapAdjustCruise
      # event would make selfdrived cycle the current personality instead.
      if hud_distance_val in BYD_PERSONALITY_DISTANCE_VALUES and notify != 2:
        update_byd_distance_personality(self.params, self.distance_val, hud_distance_val, notify)
        self.distance_val = hud_distance_val
    else:
      if not self.distance_button_authoritative and hud_distance_val in BYD_PERSONALITY_DISTANCE_VALUES and notify != 2:
        prev_distance_val = self.distance_val
        self.distance_val = hud_distance_val
        update_byd_distance_personality(self.params, prev_distance_val, self.distance_val, notify)

      inc_distance_btn = bool(pcm.get("INC_DISTANCE_BTN", 0))
      dec_distance_btn = bool(pcm.get("DEC_DISTANCE_BTN", 0))
      inc_distance_edge = inc_distance_btn and not self.prev_inc_distance_btn
      dec_distance_edge = dec_distance_btn and not self.prev_dec_distance_btn
      self.prev_inc_distance_btn = inc_distance_btn
      self.prev_dec_distance_btn = dec_distance_btn
      if inc_distance_edge != dec_distance_edge:
        self.distance_button_authoritative = True
        direction = 1 if inc_distance_edge else -1
        self.distance_val, _ = step_byd_distance_personality(self.params, self.distance_val, direction)

    if (cp.vl["PCM_BUTTONS"]["SET_BTN"] != 0 or cp.vl["PCM_BUTTONS"]["RES_BTN"] != 0) and not ret.brakePressed:
      self.is_cruise_latch = True

    if self.op_long and bool(parser_alt.vl["ACC_CMD"]["ACC_REQ_NOT_STANDSTILL"]):
      self.is_cruise_latch = True

    if ret.cruiseState.available:
      ret.cruiseState.speedCluster = max(int(parser_alt.vl["ACC_HUD_ADAS"]["SET_SPEED"]), 30) * CV.KPH_TO_MS
    else:
      ret.cruiseState.speedCluster = 0

    ret.cruiseState.speed = ret.cruiseState.speedCluster / HUD_MULTIPLIER
    ret.cruiseState.standstill = False
    ret.cruiseState.nonAdaptive = False

    # Latch clear from ACC_CMD ACC_CONTROLLABLE_AND_ON: bit often goes low under gas or at standstill
    # while cruise should stay latched; only honor it when moving and not on the accelerator.
    acc_cmd_controllable = self.op_long and bool(parser_alt.vl["ACC_CMD"]["ACC_CONTROLLABLE_AND_ON"])
    acc_cmd_clears_latch = (
      not acc_cmd_controllable and not ret.gasPressed and not ret.standstill
    )
    # Latch clear from HUD ACC_ON1 / ACC_CONTROLLABLE_AND_ON: brief falling edges at standstill while
    # latched; do not drop the latch on HUD loss alone in that case. Include a low-speed band so
    # standstill→rollout does not clear before HUD catches up (standstill often drops first).
    hud_low_speed_hold = ret.standstill or (ret.vEgoRaw < 0.15)
    hud_clears_latch = (
      not ret.cruiseState.available and not (hud_low_speed_hold and self.is_cruise_latch)
    )
    if hud_clears_latch or ret.brakePressed or acc_cmd_clears_latch:
      self.is_cruise_latch = False

    if self.CP.carFingerprint in (CAR.BYD_SEAL, CAR.BYD_SEALION7, CAR.BYD_SEAL6, CAR.BYD_SHARK, CAR.BYD_M6, CAR.BYD_SEALION8_DMI, CAR.BYD_ATTO3_ULTRA):
      ret.cruiseState.enabled = (cruise_state := parser_alt.vl["ACC_HUD_ADAS"]["CRUISE_STATE"]) in (3, 5, 6, 7)
      self.cruise_standstill = cruise_state in (6, 7) and ret.standstill
      self.standstill_wait = cruise_state == 7
      if self.is_sealion8_dmi:
        ret.cruiseState.standstill = self.cruise_standstill
    else:
      ret.cruiseState.enabled = self.is_cruise_latch

    ret.leftBlinker = bool(cp.vl["STALKS"]["LEFT_BLINKER"])
    ret.rightBlinker = bool(cp.vl["STALKS"]["RIGHT_BLINKER"])
    ret.genericToggle = bool(cp.vl["STALKS"]["GENERIC_TOGGLE"])
    ret.espDisabled = False

    if self.CP.carFingerprint != CAR.BYD_SEAL6:
      ret.leftBlindspot = bool(cp.vl["BSM"]["LEFT_APPROACH"])
      ret.rightBlindspot = bool(cp.vl["BSM"]["RIGHT_APPROACH"])

    self.lss_state = cp_cam.vl["LKAS_HUD_ADAS"]["LSS_STATE"]
    self.lss_alert = cp_cam.vl["LKAS_HUD_ADAS"]["SETTINGS"]
    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CarState.get_can_parser(CP),
      Bus.cam: CarState.get_cam_can_parser(CP),
    }

  @staticmethod
  def get_can_parser(CP):
    signals = [
      ("DRIVE_STATE", 50),
      ("PEDAL", 50),
      ("METER_CLUSTER", 20),
      ("STEER_MODULE_2", 100),
      ("STEERING_TORQUE", 50),
      ("STALKS", math.nan),
      ("PCM_BUTTONS", math.nan),
      ("WHEEL_SPEED_ALT" if CP.carFingerprint == CAR.BYD_SEALION8_DMI else "WHEEL_SPEED", 50),
    ]

    if CP.carFingerprint != CAR.BYD_SEAL6:
      signals.append(("BSM", 20))

    if CP.carFingerprint == CAR.BYD_SEALION8_DMI:
      signals.append(("ACC_CMD", 50))
      signals.append(("ACC_HUD_ADAS", 50))
      signals.append(("ECM", math.nan))
      signals.append(("ACCEL_SENSOR", math.nan))
      signals.append(("ACC_AEB", math.nan))
      signals.append(("EPB_NG", math.nan))
      signals.append(("ESC", math.nan))
      signals.append(("IPB", math.nan))
      signals.append(("PEDAL_PRESSED", math.nan))
      signals.append(("YAW_SENSOR", math.nan))

    return CANParser(DBC[CP.carFingerprint]["pt"], signals, CANBUS.main_bus)

  @staticmethod
  def get_cam_can_parser(CP):
    signals = [
      ("LKAS_HUD_ADAS", 50),
      ("STEERING_MODULE_ADAS", 50),
    ]

    if CP.carFingerprint in BYD_CAM_BUS_ACC_PLATFORMS:
      signals.append(("ACC_CMD", 50))
      signals.append(("ACC_HUD_ADAS", 50))

    # This Sealion 8 capture has full-rate copies on the PT bus and sparse stale
    # duplicates on bus 2. Keep reading these HUD/steering health fields from bus 0.
    bus = CANBUS.main_bus if CP.carFingerprint == CAR.BYD_SEALION8_DMI else CANBUS.cam_bus
    return CANParser(DBC[CP.carFingerprint]["pt"], signals, bus)
