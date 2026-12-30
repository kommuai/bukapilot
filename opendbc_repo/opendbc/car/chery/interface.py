from opendbc.car import structs
from opendbc.car import get_safety_config
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.chery.carcontroller import CarController
from opendbc.car.chery.carstate import CarState
from opendbc.car.chery.radar_interface import RadarInterface
from opendbc.car.chery.values import (
  CAR,
  HUD_OVERRIDE_DISABLED,
  TIGGO_PLATFORMS,
  TORQUE_SPOOF_DISABLED,
  CHERY_ICAUR_SAFETY_PARAM,
  CHERY_JETOUR_SAFETY_PARAM,
  CHERY_OMODA_NO_TORQUE_SPOOF_PARAM,
  CHERY_OMODA_SAFETY_PARAM,
  TIGGO_DISABLE_STOP_AND_GO,
  CHERY_NATIVE_HUD_FWD_PARAM,
  CHERY_TIGGO22_SAFETY_PARAM,
  TIGGO22_PID_KF,
  TIGGO22_PID_KP_BP,
  TIGGO22_PID_KP_V,
)


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs):
    del fingerprint, car_fw, alpha_long, is_release, docs
    ret.brand = "chery"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.chery)]
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerLimitTimer = 0.6
    ret.steerActuatorDelay = 0.01
    ret.centerToFront = ret.wheelbase * 0.44
    ret.tireStiffnessFactor = 0.9871
    ret.wheelSpeedFactor = 0.832
    ret.openpilotLongitudinalControl = False
    ret.radarUnavailable = True
    if candidate == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      ret.wheelSpeedFactor = 0.891
      ret.safetyConfigs[0].safetyParam |= CHERY_JETOUR_SAFETY_PARAM | CHERY_NATIVE_HUD_FWD_PARAM
      ret.autoResumeSng = False
      ret.steerActuatorDelay = 0.08
      ret.openpilotLongitudinalControl = True
      ret.radarUnavailable = False
      ret.longitudinalActuatorDelay = 0.5
      ret.stopAccel = -2.0
    elif candidate == CAR.CHERY_OMODA_5:
      ret.safetyConfigs[0].safetyParam = CHERY_OMODA_SAFETY_PARAM
    elif candidate == CAR.CHERY_TIGGO_8_PRO_2025:
      if TIGGO_DISABLE_STOP_AND_GO:
        ret.autoResumeSng = False
    elif candidate == CAR.CHERY_TIGGO_8_PRO_2022_2024:
      # 2022-24: HUD on bus 1, 0x220 EPS torque (PI), stock LKAS not Jaecoo 0x345.
      ret.steerControlType = structs.CarParams.SteerControlType.torque
      ret.steerActuatorDelay = 0.10
      ret.lateralTuning.init("pid")
      ret.lateralTuning.pid.kpBP, ret.lateralTuning.pid.kpV = TIGGO22_PID_KP_BP, TIGGO22_PID_KP_V
      ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kiV = [[0.], [0.02]]
      ret.lateralTuning.pid.kf = TIGGO22_PID_KF
      ret.safetyConfigs[0].safetyParam |= CHERY_TIGGO22_SAFETY_PARAM
      ret.autoResumeSng = False
    elif candidate == CAR.CHERY_ICAUR_03:
      ret.safetyConfigs[0].safetyParam = CHERY_ICAUR_SAFETY_PARAM
      # GPS origin-fit on 2026-07-13--04-13-59: 13-bit DBC raw (scale 1) × ~0.01756 ≈ gpsLocation.speed
      # (supersedes 8-bit×0.55; 0.55/32=0.0171875 was a close prior guess).
      ret.wheelSpeedFactor = 0.01756
    if TORQUE_SPOOF_DISABLED.get(candidate, False):
      ret.safetyConfigs[0].safetyParam |= CHERY_OMODA_NO_TORQUE_SPOOF_PARAM
    if candidate in TIGGO_PLATFORMS and HUD_OVERRIDE_DISABLED[candidate]:
      ret.safetyConfigs[0].safetyParam |= CHERY_NATIVE_HUD_FWD_PARAM
    return ret
