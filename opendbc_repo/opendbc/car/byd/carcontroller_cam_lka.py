import numpy as np

from opendbc.can.packer import CANPacker

from opendbc.car.byd.cam_lka_can import (
  create_accel_command,
  create_can_steer_command,
  create_lkas_hud,
  create_resume_sequence,
  create_steering_torque_spoof_camera,
  send_buttons,
)
from opendbc.car.byd.values import (
  DBC, CAR, CANBUS, BYD_OP_LONG_PLATFORMS, BYD_ATTO_STYLE_PLATFORMS, PLATFORM_CAM_LKA, ACCEL_MULT,
)
from opendbc.car.byd.cam_lka_params import (
  CamLkaCarControllerParams as CarControllerParams, CamLkaSafetyControllerParams,
)


def get_safety_CP():
  from opendbc.car.byd.interface import CarInterface
  return CarInterface.get_non_essential_params("BYD_ATTO_3")
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.sng_helper import SngHelper
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_std_steer_angle_limits, apply_steer_angle_limits_vm, lowpass_steer_cmd

STEER_LOWPASS_HZ = 2
STEER_DT = 0.02
MAX_STEER_ANGLE_OFFSET_DEG = 10
# Degrees: warn on HUD when command hits angle safety envelope (meas offset or global max).
STEER_ANGLE_LIMIT_WARN_EPS_DEG = 0.08
# Seal 6 angle path: hard-drop STEER_REQ on driver override (MAIN_TORQUE only).
# Thresholds from Seal6 logs: straight LKA (no driver) p95=7.6 Nm, p50=0.7 Nm.
SEAL6_DRIVER_OVERRIDE_ENABLED = True
SEAL6_OVERRIDE_ENTER_NM = 25
SEAL6_OVERRIDE_EXIT_NM = 4
SEAL6_OVERRIDE_ENTER_FRAMES = 5   # 50ms at 100Hz CC; drop LKA torque glitches
SEAL6_OVERRIDE_EXIT_FRAMES = 20   # 0.2s at 100Hz CC
LKA_COOLDOWN_MIN_FRAMES = 30
SPOOF_DURATION_FRAMES = 50
SPOOF_CYCLE_FRAMES = 150
SNG_INITIAL_PRESS_DELAY_S = 30  # Seal/SL7/Shark only
SNG_RESUME_STEP_FRAMES = 5  # 50 ms at 100 Hz


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(DBC[CP.carFingerprint]["pt"])

    self.lka_active = False
    self.last_apply_angle = 0
    self.prev_steer_req = False
    self.VM = VehicleModel(get_safety_CP())
    self.accel_mult = ACCEL_MULT.get(CP.carFingerprint, 1)
    self.lka_cooldown = 0
    self.prev_press = False
    self.prev_res_press = False
    self.prev_cruise_enabled = self.sng_ready_enter = False
    self.lka_latched = False
    self.button_send_bus = CANBUS.cam_bus if CP.carFingerprint in BYD_ATTO_STYLE_PLATFORMS else CANBUS.main_bus
    self.seal6_steer_override = False
    self.seal6_override_clear = 0
    self.seal6_override_enter = 0
    self.resume_sequence_frames = []
    self.resume_sequence_next_frame = 0
    self.sng_saw_wait = False
    self.sng_tx_count = 0
    self.sng = (
      SngHelper(SNG_INITIAL_PRESS_DELAY_S)
      if CP.carFingerprint not in BYD_OP_LONG_PLATFORMS and CP.carFingerprint != CAR.BYD_SEALION8_DMI else None
    )

  def _start_sng_resume_sequence(self, CS):
    if not (idle := CS.sng_pcm_idle) or len(idle) < 8 or not (msgs := create_resume_sequence(self.packer, idle, self.button_send_bus)):
      return None
    self.resume_sequence_frames = msgs[1:]
    self.resume_sequence_next_frame = self.frame + SNG_RESUME_STEP_FRAMES
    return msgs[0]

  def _update_sng(self, CC, CS, can_sends):
    if self.sng is None or self.CP.openpilotLongitudinalControl:
      return

    # Seal-style stock ACC SNG: drain SET+RES burst on main bus.
    if frames := self.resume_sequence_frames:
      if self.frame >= self.resume_sequence_next_frame:
        can_sends.append(frames.pop(0))
        self.resume_sequence_next_frame = self.frame + SNG_RESUME_STEP_FRAMES
        if not frames:
          self.sng.pressed(self.frame)
      if CS.res_btn or CS.out.gasPressed or CS.out.brakePressed:
        self.sng.pressed(self.frame)
      return

    # Latch ACC rising while already stopped so HUD lag still uses 0s not 30s delay.
    self.sng_ready_enter = ((cruise_enabled := CS.out.cruiseState.enabled) and not self.prev_cruise_enabled or self.sng_ready_enter) and CS.out.standstill
    self.prev_cruise_enabled = cruise_enabled

    if not CS.cruise_standstill:
      self.sng_saw_wait = self.sng_tx_count = 0
    elif CS.standstill_wait:
      self.sng_saw_wait = True

    if self.sng.tick(
      self.frame,
      CS.cruise_standstill,
      CS.out.gasPressed,
      CS.res_btn,
      CS.out.brakePressed,
      self.sng.lead_ready(),
      ready_on_enter=self.sng_ready_enter,
    ) is True and (CS.standstill_wait or not self.sng_saw_wait and not self.sng_tx_count):
      if frame := self._start_sng_resume_sequence(CS):
        can_sends.append(frame)
        self.sng_tx_count += 1

  def _update_lka_latch_state(self, CS):
    if self.CP.carFingerprint == CAR.BYD_SEAL6:
      # Seal 6: ICC/RES engage ACC via CRUISE_STATE; LKA follows cruise enabled.
      if CS.out.cruiseState.enabled:
        self.lka_cooldown += 1
        self.lka_active = True
      else:
        self.lka_active = False
        self.lka_cooldown = 0
    elif self.CP.carFingerprint in (CAR.BYD_M6, CAR.BYD_SEAL, CAR.BYD_SHARK, CAR.BYD_SEALION7):
      lkas_rising = CS.lkas_rdy_btn and not self.prev_press
      if lkas_rising:
        if not self.lka_latched:
          self.lka_latched = True
        else:
          self.lka_latched = False
          self.lka_cooldown = 0
          self.lka_active = False
      elif (
        self.CP.carFingerprint == CAR.BYD_SHARK
        and CS.res_btn
        and not self.prev_res_press
        and not self.lka_latched
      ):
        # Shark: stock RES (resume) also arms LKA latch; disengage still via LKAS btn or brake.
        self.lka_latched = True
      self.prev_press = CS.lkas_rdy_btn
      self.prev_res_press = CS.res_btn

      if CS.out.brakePressed:
        self.lka_latched = False
        self.lka_cooldown = 0
        self.lka_active = False
      elif self.lka_latched:
        self.lka_active = True
        self.lka_cooldown += 1
    else:
      # Atto 3: STEER_ACTIVE arms lateral; LKAS button disarms when HUD LKA is off.
      if CS.lka_on:
        self.lka_cooldown += 1
        self.lka_active = True
      if not CS.lka_on and CS.lkas_rdy_btn:
        self.lka_active = False
        self.lka_cooldown = 0

  def _compute_apply_angle(self, CS, actuators, lat_active):
    meas_deg = CS.out.steeringAngleDeg
    if not lat_active:
      return meas_deg, False

    limits = CarControllerParams.ANGLE_LIMITS
    after_lowpass = lowpass_steer_cmd(actuators.steeringAngleDeg, self.last_apply_angle, cutoff_hz=STEER_LOWPASS_HZ, dt=STEER_DT)
    # Apply the camera branch's measured-angle window to the target before either
    # rate limiter, so no later clip can undo the camera or Panda safety limits.
    requested_angle = float(np.clip(
      after_lowpass,
      meas_deg - MAX_STEER_ANGLE_OFFSET_DEG,
      meas_deg + MAX_STEER_ANGLE_OFFSET_DEG,
    ))
    camera_limited = apply_std_steer_angle_limits(
      requested_angle,
      self.last_apply_angle,
      CS.out.vEgo,
      meas_deg,
      lat_active,
      limits,
    )
    # Panda and CarState use calibrated wheel speed. Keep the Panda tolerance as headroom.
    apply_angle = apply_steer_angle_limits_vm(
      camera_limited,
      self.last_apply_angle,
      CS.out.vEgoRaw,
      meas_deg,
      lat_active,
      CamLkaSafetyControllerParams,
      self.VM,
    )
    self.last_apply_angle = apply_angle

    eps = STEER_ANGLE_LIMIT_WARN_EPS_DEG
    steer_angle_limited = abs(after_lowpass - apply_angle) > eps
    return apply_angle, steer_angle_limited

  def update(self, CC, CS, now_nanos):
    del now_nanos
    if self.CP.carFingerprint == CAR.BYD_SEALION8_DMI:
      return CC.actuators.as_builder(), []
    can_sends = []
    enabled = CC.latActive
    actuators = CC.actuators
    pcm_cancel_cmd = CC.cruiseControl.cancel

    self._update_lka_latch_state(CS)
    self._update_sng(CC, CS, can_sends)

    lat_active = (self.lka_cooldown > LKA_COOLDOWN_MIN_FRAMES) and enabled and self.lka_active and not CS.out.standstill
    steer_req = lat_active
    if self.CP.carFingerprint == CAR.BYD_SEAL6 and SEAL6_DRIVER_OVERRIDE_ENABLED:
      driver_torque = abs(CS.out.steeringTorque)
      if not lat_active:
        self.seal6_steer_override = False
        self.seal6_override_clear = 0
        self.seal6_override_enter = 0
      elif self.seal6_steer_override:
        if driver_torque <= SEAL6_OVERRIDE_EXIT_NM:
          self.seal6_override_clear += 1
          if self.seal6_override_clear >= SEAL6_OVERRIDE_EXIT_FRAMES:
            self.seal6_steer_override = False
            self.seal6_override_clear = 0
            self.seal6_override_enter = 0
            self.last_apply_angle = CS.out.steeringAngleDeg
        else:
          self.seal6_override_clear = 0
      elif driver_torque >= SEAL6_OVERRIDE_ENTER_NM:
        self.seal6_override_enter += 1
        if self.seal6_override_enter >= SEAL6_OVERRIDE_ENTER_FRAMES:
          self.seal6_steer_override = True
          self.seal6_override_clear = 0
          self.seal6_override_enter = 0
      else:
        self.seal6_override_enter = 0
      if self.seal6_steer_override:
        steer_req = False
    elif self.CP.carFingerprint == CAR.BYD_SEAL6:
      self.seal6_steer_override = False
      self.seal6_override_clear = 0
      self.seal6_override_enter = 0

    # Start each active interval from the measured wheel angle, matching Panda's
    # inactive-command reset and preventing a stale rate-limiter baseline.
    if steer_req and not self.prev_steer_req:
      self.last_apply_angle = CS.out.steeringAngleDeg
    self.prev_steer_req = steer_req

    apply_angle = CS.out.steeringAngleDeg
    hand_on_wheel_warning = False
    # Steer TX is normally 50Hz; while Seal6 is overriding, TX STEER_REQ=0 every frame so the
    # EPS never sees a gap that looks like "still requesting" between even frames.
    send_steer = (self.frame % 2) == 0 or (
      self.CP.carFingerprint == CAR.BYD_SEAL6 and self.seal6_steer_override
    )
    if send_steer:
      if self.frame % 2 == 0:
        apply_angle, steer_angle_limited = self._compute_apply_angle(CS, actuators, lat_active)
      else:
        steer_angle_limited = False
      if not steer_req:
        apply_angle = CS.out.steeringAngleDeg
        self.last_apply_angle = apply_angle
        steer_angle_limited = False
      hand_on_wheel_warning = bool(lat_active and steer_angle_limited)
      can_sends.append(
        create_can_steer_command(
          self.packer,
          apply_angle,
          steer_req if self.CP.carFingerprint == CAR.BYD_SEAL6 else lat_active,
          CS.out.standstill,
          CS.lkas_healthy,
          CS.lkas_rdy_btn or CS.out.brakePressed,
        )
      )
      if self.frame % 2 == 0:
        can_sends.append(
          create_lkas_hud(
            self.packer,
            lat_active,
            CS.lss_state,
            CS.lss_alert,
            CS.tsr,
            CS.HMA,
            CS.pt2,
            CS.pt3,
            CS.pt4,
            CS.pt5,
            CS.lkas_hud_status_passthrough,
            CS.lka_on,
            hand_on_wheel_warning,
          )
        )

        if self.CP.carFingerprint in BYD_OP_LONG_PLATFORMS and self.CP.openpilotLongitudinalControl:
          long_active = CC.enabled and not CS.out.gasPressed
          brake_hold = CS.out.standstill and actuators.accel < 0
          can_sends.append(create_accel_command(self.packer, actuators.accel, long_active, self.accel_mult, brake_hold))

    if self.CP.carFingerprint in PLATFORM_CAM_LKA:
      if self.CP.carFingerprint == CAR.BYD_ATTO_3:
        spoof_active = True
        send_spoof = (self.frame % 2) == 0
      else:
        cycle_position = self.frame % SPOOF_CYCLE_FRAMES
        spoof_active = cycle_position < SPOOF_DURATION_FRAMES
        if self.CP.carFingerprint == CAR.BYD_SEAL6 and not steer_req:
          spoof_active = False
        send_spoof = (self.frame % 5) == 0

      if send_spoof:
        can_sends.append(
          create_steering_torque_spoof_camera(self.packer, lat_active, CS.out.steeringTorque, spoof_active)
        )

    if pcm_cancel_cmd:
      # OP-long uses ACC_CMD for cancel; ACC_ON_BTN on PCM is blocked when cruise is disengaged.
      if not (self.CP.carFingerprint in BYD_OP_LONG_PLATFORMS and self.CP.openpilotLongitudinalControl):
        can_sends.append(send_buttons(self.packer, 0, 1, self.button_send_bus))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = apply_angle

    self.frame += 1
    return new_actuators, can_sends
