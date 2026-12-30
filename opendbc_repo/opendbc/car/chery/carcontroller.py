import math
import os

from opendbc.car import structs
from opendbc.can.packer import CANPacker

from opendbc.car import DT_CTRL
from opendbc.car.chery import cherycan
from opendbc.car.chery.values import (
  CANBUS,
  AUTORESUME_BURST_FRAMES,
  AUTORESUME_CYCLE_S,
  CAR,
  CarControllerParams,
  DBC,
  EPS_SPOOF_STEP,
  EPS_TAP_FRAMES,
  EPS_TAP_PERIOD_FRAMES,
  EPS_TAP_TORQUE,
  HUD_STEP,
  HUD_OVERRIDE_DISABLED,
  ICAUR_DRIVER_OVERRIDE_ENABLED,
  ICAUR_LKAS_CMD_DEADBAND_DEG,
  ICAUR_OVERRIDE_EXIT,
  ICAUR_OVERRIDE_EXIT_FRAMES,
  ICAUR_OVERRIDE_INSTANT_TORQUE,
  ICAUR_OVERRIDE_OPPOSING_TORQUE,
  LANE_KEEP_STEP,
  LKAS_INFO_STEP,
  OMODA_PCM_DISABLE_RES_CYCLE_S,
  TORQUE_SPOOF_DISABLED,
  Tiggo22SteerLimits,
  STEER_LOWPASS_ALPHA,
)
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_std_steer_angle_limits, lowpass_steer_cmd

ButtonType = structs.CarState.ButtonEvent.Type
_JETOUR_T1_PHEV = CAR.CHERY_JETOUR_T1_IDM_PHEV
T1_EMERGENCY_ON = -1.5
T1_EMERGENCY_OFF = -1.0
T1_ACCEL_STEP = 0.06
T1_START_ACCEL = 0.5
T1_MAX_ANGLE = 360.0
T1_MAX_LATERAL_ACCEL = 3.0 + 9.81 * 0.06
T1_ANGLE_STEP = 5.0


def t1_angle_limit(CS) -> float:
  v = max(CS.out.vEgo, CS.out.vEgoRaw, 1.0)
  return min(math.degrees(T1_MAX_LATERAL_ACCEL / (v * v) * 41.44 * (1 + 0.0016 * v * v)), T1_MAX_ANGLE)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(DBC[CP.carFingerprint]["pt"])
    self.last_apply_angle: float | None = None
    self.prev_brake_pressed = False
    self.prev_cruise_enabled = False
    self.prev_cruise_state = 3
    self.omoda_pcm_disable_pending = False
    self.omoda_pcm_disable_recovery = False  # Omoda: pcmDisable at standstill → RES until cruise on
    self.omoda_pcm_disable_idle_seen = False  # saw CRUISE_STATE=IDLE before first RES
    self.omoda_pcm_disable_burst_left = 0
    self.omoda_pcm_disable_last_burst_frame = -10_000

    # ACC arming + auto-resume from standstill state.
    self.acc_armed = False
    self.autoresume_burst_left = 0
    self.autoresume_last_burst_frame = -10_000
    self.autoresume_burst_idx = 0  # alternates RES (even) / SET (odd)
    self.hud_counter = 0
    self.eps_spoof_counter = 0
    self.t1_wait_for_angle = True
    self.t1_last_touch_frame = None
    self.t1_touch_end_frame = 0
    self.t1_resume_frames = 0
    self.t1_tap_left = 0
    self.t1_tap_next = 0
    self.t1_cnt = [0, 0, 0]
    self.t1_mode7_count = 0
    self.t1_release_frames = 0
    self.t1_emergency_braking = False
    self.t1_last_accel = None
    self.t1_last_accel_tx = None
    self.eps_spoof_armed = False  # latched on first cam-spoof frame to sync with PT counter
    self.eps_tap_active_for = 0   # frames remaining on the current HOW-suppression tap
    # iCaur steer override latch (pressed / firm yank / opposing torque)
    self.icaur_steer_override = False
    self.icaur_override_clear = 0
    self.tiggo22_lk_counter = 0
    self.steer_status_counter = 0
    self.apply_torque_last = 0

  @staticmethod
  def _driver_opposes_lkas(CS, cmd_angle_deg: float) -> bool:
    """True when |T| is high and driver torque opposes the LKAS angle command."""
    cmd_delta = cmd_angle_deg - CS.out.steeringAngleDeg
    if abs(cmd_delta) <= ICAUR_LKAS_CMD_DEADBAND_DEG:
      return False
    cmd_dir = 1 if cmd_delta > 0 else -1

    driver_torque = abs(CS.out.steeringTorque)
    if driver_torque < ICAUR_OVERRIDE_OPPOSING_TORQUE:
      return False

    driver_dir = CS.out.steeringTorqueEps
    if driver_dir == 0:
      return False
    driver_dir = 1 if driver_dir > 0 else -1
    return driver_dir != cmd_dir

  def _update_icaur_steer_override(self, CS, lat_active: bool, cmd_angle_deg: float) -> bool:
    """Latch on pressed, firm yank, or opposing LKAS; exit on low torque hysteresis."""
    if not ICAUR_DRIVER_OVERRIDE_ENABLED:
      self.icaur_steer_override = False
      self.icaur_override_clear = 0
      return False

    driver_torque = abs(CS.out.steeringTorque)
    if not lat_active:
      self.icaur_steer_override = False
      self.icaur_override_clear = 0
      return False

    # pressed: CarState 1-frame |T|>=PRESSED (7). instant: |T|>=20. opposing: |T|>=10 curve-safe.
    wants_override = (
      CS.out.steeringPressed
      or driver_torque >= ICAUR_OVERRIDE_INSTANT_TORQUE
      or self._driver_opposes_lkas(CS, cmd_angle_deg)
    )

    if self.icaur_steer_override:
      if driver_torque <= ICAUR_OVERRIDE_EXIT:
        self.icaur_override_clear += 1
        if self.icaur_override_clear >= ICAUR_OVERRIDE_EXIT_FRAMES:
          self.icaur_steer_override = False
          self.icaur_override_clear = 0
          self.last_apply_angle = CS.out.steeringAngleDeg
      else:
        self.icaur_override_clear = 0
    elif wants_override:
      self.icaur_steer_override = True
      self.icaur_override_clear = 0
    return self.icaur_steer_override

  def _compute_apply_angle(self, CS, actuators, steer_req):
    if not steer_req:
      return CS.out.steeringAngleDeg
    meas = CS.out.steeringAngleDeg
    prev = self.last_apply_angle if self.last_apply_angle is not None else meas
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:
      kph = CS.out.vEgo * 3.6
      freq = 3.0 + 7.0 * min(max((kph - 20.0) / 30.0, 0.0), 1.0)
      alpha = math.exp(-2.0 * math.pi * freq * 0.02)
      filtered = alpha * prev + (1.0 - alpha) * actuators.steeringAngleDeg
      filtered += CS.t1_steering_blend * (meas - filtered)
      limit = t1_angle_limit(CS)
      target = min(max(filtered, -limit), limit)
      self.last_apply_angle = float(min(max(target, prev - T1_ANGLE_STEP), prev + T1_ANGLE_STEP))
      return self.last_apply_angle
    filtered = lowpass_steer_cmd(actuators.steeringAngleDeg, self.last_apply_angle, alpha=STEER_LOWPASS_ALPHA)
    self.last_apply_angle = apply_std_steer_angle_limits(
      filtered, prev, CS.out.vEgo, meas, True, CarControllerParams.ANGLE_LIMITS,
    )
    return self.last_apply_angle

  def _update_acc_armed(self, CS):
    """Arm when stock ACC is on; disarm on explicit driver intent."""
    omoda = self.CP.carFingerprint == CAR.CHERY_OMODA_5

    # Omoda arms even at standstill (pcmDisable recovery relies on it). Jaecoo/Tiggo keep
    # the original "arm only while moving" behavior to avoid standstill button injection.
    if CS.out.cruiseState.enabled and (omoda or not CS.out.standstill):
      self.acc_armed = True

    if omoda:
      if self.prev_cruise_state == 3 and CS.cruise_state == 1 and CS.out.standstill:
        self.omoda_pcm_disable_recovery = True
        self.omoda_pcm_disable_pending = False
        self._omoda_pcm_disable_recovery_started()
      if self.prev_cruise_enabled and not CS.out.cruiseState.enabled:
        self.omoda_pcm_disable_pending = True
        if CS.out.standstill:
          self.omoda_pcm_disable_recovery = True
          self.omoda_pcm_disable_pending = False
          self._omoda_pcm_disable_recovery_started()
      if CS.out.cruiseState.enabled:
        self.omoda_pcm_disable_pending = False
        self.omoda_pcm_disable_recovery = False
        self.omoda_pcm_disable_idle_seen = False
        self.omoda_pcm_disable_burst_left = 0
      elif self.omoda_pcm_disable_pending and CS.out.standstill:
        self.omoda_pcm_disable_recovery = True
        self.omoda_pcm_disable_pending = False
        self._omoda_pcm_disable_recovery_started()

    brake_edge = CS.out.brakePressed and not self.prev_brake_pressed
    icc_press = any(be.pressed and be.type == ButtonType.altButton2 for be in CS.out.buttonEvents)
    if brake_edge or icc_press:
      self.acc_armed = False
      if omoda:
        self.omoda_pcm_disable_pending = False
        self.omoda_pcm_disable_recovery = False
        self.omoda_pcm_disable_idle_seen = False
        self.omoda_pcm_disable_burst_left = 0
    self.prev_brake_pressed = CS.out.brakePressed
    self.prev_cruise_enabled = CS.out.cruiseState.enabled
    self.prev_cruise_state = CS.cruise_state

  def _omoda_pcm_disable_recovery_started(self):
    # Allow first RES as soon as stock PCM reports CRUISE_STATE=IDLE at standstill.
    self.omoda_pcm_disable_idle_seen = False
    self.omoda_pcm_disable_last_burst_frame = self.frame - int(OMODA_PCM_DISABLE_RES_CYCLE_S / DT_CTRL)
    self.omoda_pcm_disable_burst_left = 0

  def _auto_resume(self, CS, can_sends):
    """Periodic RES/SET at standstill. Omoda: RES-only repeat after pcmDisable until cruise on."""
    omoda = self.CP.carFingerprint == CAR.CHERY_OMODA_5
    omoda_recovery = (
      omoda and self.omoda_pcm_disable_recovery
      and not CS.out.cruiseState.enabled and CS.out.standstill
    )

    if omoda_recovery:
      if CS.out.brakePressed:
        return
      # Wait for stock PCM to drop to IDLE (~1s after stop); then keep RES until ENABLE (3).
      if CS.cruise_state == 1:
        self.omoda_pcm_disable_idle_seen = True
      if not self.omoda_pcm_disable_idle_seen or CS.cruise_state == 3:
        return
      elapsed = (self.frame - self.omoda_pcm_disable_last_burst_frame) * DT_CTRL
      if self.omoda_pcm_disable_burst_left == 0 and elapsed >= OMODA_PCM_DISABLE_RES_CYCLE_S:
        self.omoda_pcm_disable_burst_left = AUTORESUME_BURST_FRAMES
        self.omoda_pcm_disable_last_burst_frame = self.frame
      if self.omoda_pcm_disable_burst_left > 0 and self.frame % 2 == 0:
        ctr = (CS.pcm_button_counter + 1) % 16
        can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 0, "RES_BUTTON"))
        can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 2, "RES_BUTTON"))
        self.omoda_pcm_disable_burst_left -= 1
      return

    # Omoda never uses the Jaecoo RES/SET standstill alternation — only pcmDisable recovery above.
    # iCaur has no PCM_BUTTONS (0x360) on the bus — do not inject Jaecoo button frames.
    # Tiggo 8 (2025 + 2022-24): no stop-and-go button or pedal injection.
    if omoda or self.CP.carFingerprint in (CAR.CHERY_ICAUR_03, _JETOUR_T1_PHEV):
      return
    if self.CP.carFingerprint in (CAR.CHERY_TIGGO_8_PRO_2022_2024, CAR.CHERY_TIGGO_8_PRO_2025):
      return

    hard_disarm = self.CP.openpilotLongitudinalControl or not self.acc_armed
    if hard_disarm or not CS.out.standstill or CS.out.brakePressed:
      self.autoresume_burst_left = 0
      if hard_disarm:
        self.autoresume_burst_idx = 0
      return

    elapsed = (self.frame - self.autoresume_last_burst_frame) * DT_CTRL
    if self.autoresume_burst_left == 0 and elapsed >= AUTORESUME_CYCLE_S:
      self.autoresume_burst_left = AUTORESUME_BURST_FRAMES
      self.autoresume_last_burst_frame = self.frame

    if self.autoresume_burst_left > 0 and self.frame % 2 == 0:
      button = "CRUISE_BUTTON" if self.autoresume_burst_idx % 2 else "RES_BUTTON"
      ctr = (CS.pcm_button_counter + 1) % 16
      can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 0, button))
      can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 2, button))
      self.autoresume_burst_left -= 1
      if self.autoresume_burst_left == 0:
        self.autoresume_burst_idx += 1

  def _t1_gas_tap(self, CC, CS, can_sends):
    """Send a short camera-only pedal tap to resume stock ACC from standstill."""
    mode = CS.t1_acc_mode
    has_source_frames = CS.t1_fa is not None and CS.t1_pt107 is not None and CS.t1_pt160 is not None
    can_tap = CC.enabled and CC.longActive and not CS.out.brakePressed and not CS.out.gasPressed and has_source_frames
    resume = can_tap and CS.out.standstill and mode in (5, 6) and CC.cruiseControl.resume
    self.t1_resume_frames = self.t1_resume_frames + 1 if resume else 0
    if self.t1_tap_left == 0 and self.t1_resume_frames >= 3 and self.frame >= self.t1_tap_next:
      self.t1_tap_left = 30  # 0.3 s.
      self.t1_tap_next = self.frame + 300  # At most one tap every 3 s.
      self.t1_cnt = [CS.t1_fa[4], CS.t1_pt107[30] & 0xF, CS.t1_pt160[6] & 0xF]
      self.t1_mode7_count = 0
      self.t1_release_frames = 0
    # Wait for three cycles in camera mode 7 before releasing the tap.
    tap_allowed = can_tap and CS.out.standstill and mode in (3, 5, 6, 7)
    if self.t1_tap_left > 0:
      if not tap_allowed:
        self.t1_tap_left = 0
        self.t1_release_frames = 0
        return
      self.t1_mode7_count = self.t1_mode7_count + 1 if mode == 7 else 0
      if self.t1_mode7_count >= 3:
        self.t1_tap_left = 0
        self.t1_release_frames = 2
      else:
        self.t1_cnt = [(c + 1) & 0xF for c in self.t1_cnt]
        can_sends.append(cherycan.create_t1_gas_tap2(CS.t1_fa, self.t1_cnt[0]))
        can_sends.append(cherycan.create_t1_pt107(CS.t1_pt107, self.t1_cnt[1]))
        can_sends.append(cherycan.create_t1_pt160(CS.t1_pt160, self.t1_cnt[2]))
        self.t1_tap_left -= 1
        if self.t1_tap_left == 0:
          self.t1_release_frames = 2
        return
    if self.t1_release_frames > 0:
      if not (can_tap and CS.out.standstill):
        self.t1_release_frames = 0
        return
      self.t1_cnt = [(c + 1) & 0xF for c in self.t1_cnt]
      can_sends.append(cherycan.create_t1_gas_tap2(CS.t1_fa, self.t1_cnt[0], pedal=0))
      can_sends.append(cherycan.create_t1_pt107(CS.t1_pt107, self.t1_cnt[1], pressed=False))
      can_sends.append(cherycan.create_t1_pt160(CS.t1_pt160, self.t1_cnt[2], demand=0))
      self.t1_release_frames -= 1

  def _update_t1_longitudinal(self, CC, CS, can_sends, now_nanos):
    """Replace fresh camera requests while openpilot has longitudinal control."""
    if not (self.CP.openpilotLongitudinalControl and CC.enabled and CC.longActive and
            CS.out.cruiseState.enabled and not CS.out.brakePressed and not CS.out.gasPressed):
      self.t1_emergency_braking = False
      self.t1_last_accel = None
      self.t1_last_accel_tx = None
      return 0.0
    if self.t1_last_accel_tx is not None and now_nanos - self.t1_last_accel_tx[0] >= 60_000_000:
      # Match Panda's stock forwarding timeout.
      self.t1_last_accel = None
      self.t1_last_accel_tx = None
      self.t1_emergency_braking = False
    for camera_frame in CS.t1_3a2:
      command = self._t1_direct_acc_3a2(CC, CS, camera_frame)
      can_sends.append(cherycan.create_t1_acc_3a2(command))
      self.t1_last_accel_tx = (now_nanos, cherycan.t1_3a2_accel(command))
    if self.t1_last_accel_tx is not None:
      return self.t1_last_accel_tx[1]
    return 0.0

  def _t1_direct_acc_3a2(self, CC, CS, d):
    """Use openpilot acceleration with stock emergency braking priority."""
    camera_accel = cherycan.t1_3a2_accel(d)
    state = d[1] & 0x1F
    if state != 0x13:
      self.t1_emergency_braking = False
      self.t1_last_accel = None if state == 0x16 else camera_accel
      return d
    if CS.out.standstill and not CC.cruiseControl.resume:
      self.t1_emergency_braking = False
      self.t1_last_accel = None
      return cherycan.t1_3a2_hold(d)
    requested_accel = min(max(float(CC.actuators.accel), -3.5), 2.0)
    if camera_accel <= T1_EMERGENCY_ON:
      self.t1_emergency_braking = True
    elif camera_accel > T1_EMERGENCY_OFF:
      self.t1_emergency_braking = False
    if self.t1_emergency_braking and camera_accel < requested_accel:
      self.t1_last_accel = camera_accel
      return d
    limit = T1_START_ACCEL if self.t1_last_accel is None else self.t1_last_accel + T1_ACCEL_STEP
    requested_accel = min(requested_accel, limit)
    self.t1_last_accel = requested_accel
    return cherycan.t1_3a2_with_accel(d, requested_accel)

  def _t1_steering_touch(self, CS, CC, steer_req):
    """Forward EPS torque and add a brief steering touch while TJA is active."""
    raw = dict(CS.lkas_info_raw)
    if CS.t1_cam_adas_state != 4:
      self.t1_last_touch_frame = None
      self.t1_touch_end_frame = 0
      return raw
    if self.t1_last_touch_frame is None or raw["MAIN_TORQUE"] >= 90:
      self.t1_last_touch_frame = self.frame  # TJA just activated or the driver applied torque.
    if not (CC.latActive and steer_req):
      self.t1_touch_end_frame = 0
      return raw
    if self.frame >= self.t1_touch_end_frame and (self.frame - self.t1_last_touch_frame) * DT_CTRL >= 6.0:
      self.t1_touch_end_frame = self.frame + int(0.5 / DT_CTRL)
      self.t1_last_touch_frame = self.frame
    if self.frame < self.t1_touch_end_frame:
      raw["MAIN_TORQUE"] = max(raw["MAIN_TORQUE"], 120.0)
    return raw

  def _torque_spoof_disabled(self) -> bool:
    return TORQUE_SPOOF_DISABLED.get(self.CP.carFingerprint, False)

  def _cam_torque_spoof_active(self, CS) -> bool:
    """Feed bus-2 torque spoofs while parked or while cruise is on.

    Pre-arms the camera path at standstill so you can engage ACC/LKAS in the
    driveway and see HOW / LKAS-fault on the meter without another drive.
    """
    if self._torque_spoof_disabled():
      return False
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:
      return CS.jetour_panda_stopped or CS.out.cruiseState.enabled
    return CS.out.standstill or CS.out.cruiseState.enabled

  def _update_tiggo22(self, CC, CS, steer_req, can_sends) -> None:
    """Generate the Tiggo 2022-24 PT replacements only while openpilot is engaged."""
    if self.frame % LANE_KEEP_STEP == 0:
      if CC.enabled:
        requested_torque = int(round(CC.actuators.torque * Tiggo22SteerLimits.STEER_MAX)) if steer_req else 0
        self.apply_torque_last = apply_driver_steer_torque_limits(
          requested_torque, self.apply_torque_last, CS.out.steeringTorqueEps, Tiggo22SteerLimits,
        )
        can_sends.append(cherycan.create_tiggo22_lane_keep_command(
          self.packer, self.apply_torque_last, steer_req, self.tiggo22_lk_counter, CANBUS.main_bus,
        ))
        self.tiggo22_lk_counter = (self.tiggo22_lk_counter + 1) % 16
      else:
        self.apply_torque_last = 0
        can_sends.append(cherycan.create_tiggo22_lane_keep_command(
          self.packer, 0, False, self.tiggo22_lk_counter, CANBUS.main_bus,
        ))
        self.tiggo22_lk_counter = (self.tiggo22_lk_counter + 1) % 16

    if self.frame % HUD_STEP == 0:
      can_sends.append(cherycan.create_steer_status_spoof(
        self.packer, self.steer_status_counter, CS.cam_steer_status, CANBUS.main_bus,
      ))
      self.steer_status_counter = (self.steer_status_counter + 1) % 16

  def update(self, CC, CS, now_nanos):
    can_sends = []

    cam_spoof = self._cam_torque_spoof_active(CS)

    lat_active = CC.latActive and not CS.out.standstill
    icaur = self.CP.carFingerprint == CAR.CHERY_ICAUR_03
    if icaur:
      driver_over = self._update_icaur_steer_override(CS, lat_active, CC.actuators.steeringAngleDeg)
    else:
      driver_over = CS.out.steeringPressed or CS.steer_related_intervention
      if self.CP.carFingerprint == _JETOUR_T1_PHEV:
        driver_over = CS.t1_driver_over or CS.steer_related_intervention
    steer_req = lat_active and not driver_over
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:
      if not steer_req:
        self.t1_wait_for_angle = True
      elif abs(CS.out.steeringAngleDeg) <= t1_angle_limit(CS):
        self.t1_wait_for_angle = False
      steer_req = steer_req and not self.t1_wait_for_angle

    apply_angle = CS.out.steeringAngleDeg
    tiggo22 = self.CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024

    if tiggo22:
      self._update_tiggo22(CC, CS, steer_req, can_sends)
    else:
      # LANE_KEEP normally at 50 Hz; while iCaur is overriding, TX STEER_REQ=0 every
      # frame so EPS never sees a gap that looks like "still requesting".
      send_lane_keep = (self.frame % LANE_KEEP_STEP == 0) or (icaur and self.icaur_steer_override)
      if send_lane_keep:
        if self.frame % LANE_KEEP_STEP == 0:
          apply_angle = self._compute_apply_angle(CS, CC.actuators, steer_req)
        if not steer_req:
          apply_angle = CS.out.steeringAngleDeg
          self.last_apply_angle = apply_angle
        can_sends.append(cherycan.create_lane_keep_command(
          self.packer, apply_angle, steer_req, CS.out.steeringAngleDeg,
        ))

    if self.frame % LKAS_INFO_STEP == 0:
      # Bus-2 mirror only when cruise is engaged. At standstill (cruise off) we let
      # panda forward the native LKAS_INFO PT->cam — injecting a stale spoof there
      # makes the cam see MAIN_TORQUE>0 with LKAS inactive, which the meter flags.
      if self.CP.carFingerprint == _JETOUR_T1_PHEV:
        if CS.out.cruiseState.enabled:
          can_sends.append(cherycan.create_lkas_info_passthrough(self.packer, self._t1_steering_touch(CS, CC, steer_req)))
      elif not self._torque_spoof_disabled():
        can_sends.extend(cherycan.create_lkas_info_torque_spoof(
          self.packer, steer_req, steer_req,
          steer_related=CS.lkas_info_steer_related,
          apply_spoof_offset=not driver_over,
          inject_on_cam=CS.out.cruiseState.enabled,
        ))

    if self.frame % HUD_STEP == 0 and not HUD_OVERRIDE_DISABLED.get(self.CP.carFingerprint, False) and self.CP.carFingerprint != _JETOUR_T1_PHEV:
      can_sends.append(cherycan.create_hud_override(self.packer, CS.cam_hud, self.hud_counter))
      self.hud_counter = (self.hud_counter + 1) % 16

    # While cam_spoof is active, panda blocks native EPS PT->cam (see chery_fwd_hook).
    # Re-emit EPS on bus 2 byte-identical to stock: real STEERING_ANGLE + real
    # DRIVER_TORQUE + self-incrementing counter (synced once to PT). To suppress the
    # hands-on-wheel warning we overlay a brief "tap" override every few seconds while
    # LKAS is actively asking — mimics the natural light hand touch (T~12) the camera
    # uses to reset its HOW timer.
    if cam_spoof:
      if not self.eps_spoof_armed:
        self.eps_spoof_counter = CS.eps_counter
        self.eps_spoof_armed = True
        self.eps_tap_active_for = 0
      if self.frame % EPS_SPOOF_STEP == 0:
        self.eps_spoof_counter = (self.eps_spoof_counter + 1) % 16

        driver_torque = CS.eps_driver_torque
        if steer_req and not driver_over:
          if self.eps_tap_active_for > 0:
            driver_torque = EPS_TAP_TORQUE
            self.eps_tap_active_for -= 1
          elif self.frame % EPS_TAP_PERIOD_FRAMES == 0:
            self.eps_tap_active_for = EPS_TAP_FRAMES - 1
            driver_torque = EPS_TAP_TORQUE
        else:
          self.eps_tap_active_for = 0

        can_sends.append(cherycan.create_eps_passthrough(
          self.packer,
          steering_angle_deg=CS.eps_steering_angle,
          driver_torque=driver_torque,
          counter=self.eps_spoof_counter,
        ))
    else:
      self.eps_spoof_armed = False
      self.eps_tap_active_for = 0

    self._update_acc_armed(CS)
    self._auto_resume(CS, can_sends)
    new_actuators = CC.actuators.as_builder()
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:
      if self.CP.openpilotLongitudinalControl:
        self._t1_gas_tap(CC, CS, can_sends)
      new_actuators.accel = self._update_t1_longitudinal(CC, CS, can_sends, now_nanos)
    if tiggo22:
      new_actuators.torque = self.apply_torque_last / Tiggo22SteerLimits.STEER_MAX
      new_actuators.torqueOutputCan = self.apply_torque_last
    else:
      new_actuators.steeringAngleDeg = apply_angle
    self.frame += 1
    return new_actuators, can_sends
