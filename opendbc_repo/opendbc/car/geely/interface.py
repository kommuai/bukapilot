from opendbc.car import get_safety_config
from opendbc.car.structs import car
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.geely.carcontroller import CarController
from opendbc.car.geely.carstate import CarState


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs):
    del fingerprint, car_fw, alpha_long, is_release, docs, candidate
    ret.brand = "geely"
    # The Geely safety mode is still under review. Keep this port fail-closed until
    # its vehicle-specific safety hooks have passed independent review.
    ret.safetyConfigs = [get_safety_config(car.CarParams.SafetyModel.noOutput)]
    ret.dashcamOnly = True
    ret.steerControlType = car.CarParams.SteerControlType.angle
    ret.steerLimitTimer = 0.6
    ret.steerActuatorDelay = 0.01

    ret.centerToFront = ret.wheelbase * 0.44
    ret.tireStiffnessFactor = 0.9871
    ret.openpilotLongitudinalControl = False
    ret.radarUnavailable = True

    ret.wheelSpeedFactor = 1.0
    return ret
