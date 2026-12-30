from dataclasses import dataclass

from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.byd.carcontroller_cam_lka import CarController as CamLkaCarController
from opendbc.car.byd.carstate_cam_lka import CarState as CamLkaCarState
from opendbc.car.byd.carcontroller_mpc_lka import CarController as MpcLkaCarController
from opendbc.car.byd.carstate_mpc_lka import CarState as MpcLkaCarState
from opendbc.car.byd.radar_interface import RadarInterface
from opendbc.car.byd.values import (
  CAR, BydFlags, BYD_SEALION8_DMI_SAFETY_PARAM, BYD_SEAL6_SAFETY_PARAM, CANBUS, BYD_OP_LONG_PLATFORMS,
  BYD_ATTO_STYLE_PLATFORMS,
)

_ANGLE_PID = ([0.52, 0.43, 0.32], [1.5, 1.4, 1.1])


@dataclass(frozen=True)
class BydControlProfile:
  state_class: type
  controller_class: type
  safety_param: int
  steer_control: structs.CarParams.SteerControlType = structs.CarParams.SteerControlType.angle
  wheel_speed_factor: float | None = None
  flags: int = 0
  pcm_cruise: bool | None = None
  radar_unavailable: bool | None = None
  min_steer_speed: float | None = None
  dashcam_only: bool | None = None
  angle_pid_tuning: bool = True


_STOCK_ACC_PROFILE = BydControlProfile(
  CamLkaCarState, CamLkaCarController, 2, radar_unavailable=True, wheel_speed_factor=0.6336,
)


BYD_CONTROL_PROFILES: dict[str, BydControlProfile] = {
  CAR.BYD_ATTO_3: BydControlProfile(CamLkaCarState, CamLkaCarController, 1),
  CAR.BYD_M6: BydControlProfile(CamLkaCarState, CamLkaCarController, 3),
  CAR.BYD_SONG_PLUS_DMI_21: BydControlProfile(
    MpcLkaCarState,
    MpcLkaCarController,
    4,
    steer_control=structs.CarParams.SteerControlType.torque,
    flags=int(BydFlags.MPC_LKA | BydFlags.ACC_ON_ESC),
    pcm_cruise=True,
    radar_unavailable=True,
    min_steer_speed=0.0,
  ),
  CAR.BYD_SEAL: _STOCK_ACC_PROFILE,
  CAR.BYD_SEALION7: _STOCK_ACC_PROFILE,
  CAR.BYD_SEAL6: BydControlProfile(
    CamLkaCarState,
    CamLkaCarController,
    BYD_SEAL6_SAFETY_PARAM,
    pcm_cruise=True,
  ),
  CAR.BYD_SHARK: _STOCK_ACC_PROFILE,
  CAR.BYD_ATTO3_ULTRA: _STOCK_ACC_PROFILE,
  CAR.BYD_SEALION8_DMI: BydControlProfile(
    CamLkaCarState,
    CamLkaCarController,
    BYD_SEALION8_DMI_SAFETY_PARAM,
    pcm_cruise=True,
    radar_unavailable=True,
    wheel_speed_factor=0.696,
    dashcam_only=True,
    angle_pid_tuning=False,
  ),
}


def _configure_byd_params(ret: structs.CarParams, candidate: str) -> None:
  ret.brand = "byd"
  ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd)]
  ret.safetyConfigs[0].safetyParam = 0
  ret.steerLimitTimer = 0.6
  ret.steerActuatorDelay = 0.01
  ret.lateralTuning.init("pid")
  ret.centerToFront = ret.wheelbase * 0.44
  ret.tireStiffnessFactor = 0.9871
  ret.openpilotLongitudinalControl = candidate in BYD_OP_LONG_PLATFORMS
  ret.lateralTuning.pid.kpBP = [0.0, 5.0, 20.0]
  ret.lateralTuning.pid.kiBP = [0.0, 5.0, 20.0]
  ret.lateralTuning.pid.kf = 0.00015
  ret.wheelSpeedFactor = 0.66
  ret.minEnableSpeed = -1
  ret.longitudinalActuatorDelay = 0.35

  profile = BYD_CONTROL_PROFILES[candidate]
  ret.steerControlType = profile.steer_control
  ret.safetyConfigs[0].safetyParam = profile.safety_param
  ret.flags |= profile.flags
  if profile.angle_pid_tuning:
    ret.lateralTuning.pid.kiV, ret.lateralTuning.pid.kpV = [list(_ANGLE_PID[0]), list(_ANGLE_PID[1])]
  if profile.wheel_speed_factor is not None:
    ret.wheelSpeedFactor = profile.wheel_speed_factor
  if profile.pcm_cruise is not None:
    ret.pcmCruise = profile.pcm_cruise
  if profile.radar_unavailable is not None:
    ret.radarUnavailable = profile.radar_unavailable
  if profile.min_steer_speed is not None:
    ret.minSteerSpeed = profile.min_steer_speed
  if profile.dashcam_only is not None:
    ret.dashcamOnly = profile.dashcam_only


class CarInterface(CarInterfaceBase):
  CarState = CamLkaCarState
  CarController = CamLkaCarController
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    if candidate not in BYD_CONTROL_PROFILES:
      raise ValueError(f"unsupported BYD platform: {candidate!r}")
    _configure_byd_params(ret, candidate)
    return ret

  def __init__(self, CP: structs.CarParams):
    profile = BYD_CONTROL_PROFILES[CP.carFingerprint]
    self.CarState = profile.state_class
    self.CarController = profile.controller_class
    super().__init__(CP)

  def update(self, can_packets):
    if not self.CP.openpilotLongitudinalControl and can_packets:
      bus = CANBUS.cam_bus if self.CP.carFingerprint in BYD_ATTO_STYLE_PLATFORMS else CANBUS.main_bus
      if isinstance(can_packets[0], int):
        _ts, frames = can_packets
      else:
        frames = can_packets
      for msg in frames:
        if hasattr(msg, "address"):
          addr, dat, src = msg.address, msg.dat, msg.src
        elif isinstance(msg, (tuple, list)) and len(msg) >= 3:
          addr, dat, src = msg[0], msg[1], msg[2]
        else:
          continue
        if addr == 0x3B0 and src == bus and len(dat) >= 8 and not dat[0] & 0x18:
          self.CS.sng_pcm_idle = bytes(dat)
    return super().update(can_packets)
