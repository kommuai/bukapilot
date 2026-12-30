from dataclasses import dataclass, field
from enum import Enum, IntFlag

from opendbc.car import CarSpecs, DbcDict, PlatformConfig, Platforms, dbc_dict
from opendbc.car.docs_definitions import CarFootnote, Column
from opendbc.car.kommu_docs import KommuCarDocs

HUD_MULTIPLIER = 1.025

PROTON_DISTANCE_TO_PERSONALITY = {
  1: 0,  # 1 bar: aggressive
  2: 1,  # 2 bars: standard
  3: 2,  # 3 bars: relaxed
}


@dataclass
class ProtonPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: dbc_dict("proton_general_pt", None))


class CANBUS:
  main_bus = 0
  radar_bus = 1
  cam_bus = 2

PROTON_SUPPORT_COMMON_FIELDS = {
  "acc_low_speed": True,
  "acc_speed_range": "0 - 150",
  "acc_stop_and_go": True,
  "lkc_torque": "Very High",
  "lkc_speed_range": "0 - 150",
  "max_steering_angle": "120°",
}

PROTON_LKC_ACC_NOTE = CarFootnote(
  "Support: Lane Keep Assist + Adaptive Cruise Control.",
  Column.LONGITUDINAL,
)


class ProtonSafetyFlags(IntFlag):
  STOCK_ACC = 1
  IGNORE_IGNITION_LINE = 2


class Footnote(Enum):
  LKC_ACC = PROTON_LKC_ACC_NOTE


class CAR(Platforms):
  PROTON_S70 = ProtonPlatformConfig(
    [
      KommuCarDocs(
        "Proton S70 2023-26",
        "All",
        footnotes=[Footnote.LKC_ACC],
        variant="Flagship, Flagship X",
        kommu_supported=True,
        **PROTON_SUPPORT_COMMON_FIELDS,
      ),
      KommuCarDocs(
        "Proton X50 FL 2025-26",
        "All",
        footnotes=[Footnote.LKC_ACC],
        variant="Premium, Flagship",
        kommu_supported=True,
        **PROTON_SUPPORT_COMMON_FIELDS,
      ),
    ],
    CarSpecs(wheelbase=2.627, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=0.7933),
  )
  PROTON_X50 = ProtonPlatformConfig(
    [
      KommuCarDocs(
        "Proton X50 2020-24",
        "All",
        footnotes=[Footnote.LKC_ACC],
        variant="Flagship",
        kommu_supported=True,
        **PROTON_SUPPORT_COMMON_FIELDS,
      )
    ],
    CarSpecs(wheelbase=2.6, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=0.7933),
    dbc_dict=dbc_dict("proton_general_pt", "proton_radar_generated"),
  )
  PROTON_X70 = ProtonPlatformConfig(
    [
      KommuCarDocs(
        "Proton X70 FL 2024-26",
        "All",
        footnotes=[Footnote.LKC_ACC],
        variant="Premium, Premium X",
        kommu_supported=True,
        **PROTON_SUPPORT_COMMON_FIELDS,
      )
    ],
    CarSpecs(wheelbase=2.67, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=0.7933),
  )
  PROTON_X90 = ProtonPlatformConfig(
    [
      KommuCarDocs(
        "Proton X90 2023-25",
        "All",
        footnotes=[Footnote.LKC_ACC],
        variant="Premium, Flagship",
        kommu_supported=True,
        **PROTON_SUPPORT_COMMON_FIELDS,
      )
    ],
    CarSpecs(wheelbase=2.805, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=0.7933),
  )


DBC = CAR.create_dbc_map()


PROTON_STEER_LIMITS = {
  CAR.PROTON_X50: 545,
  CAR.PROTON_S70: 530,
  CAR.PROTON_X70: 500,
  CAR.PROTON_X90: 256,
}


class CarControllerParams:
  STEER_STEP = 1
  STEER_DRIVER_ALLOWANCE = 0
  STEER_DRIVER_FACTOR = 30
  STEER_DRIVER_MULTIPLIER = 1

  def __init__(self, CP):
    self.STEER_MAX = PROTON_STEER_LIMITS.get(CP.carFingerprint, 530)

    if CP.carFingerprint == CAR.PROTON_X90:
      self.STEER_DELTA_UP = 3
      self.STEER_DELTA_DOWN = 8
    else:
      self.STEER_DELTA_UP = 6
      self.STEER_DELTA_DOWN = 35
