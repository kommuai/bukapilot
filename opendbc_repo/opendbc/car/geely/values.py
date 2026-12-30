import math
from dataclasses import dataclass, field
from enum import Enum

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.docs_definitions import CarDocs, CarFootnote, Column, SupportType
from opendbc.car.lateral import AngleSteeringLimits


@dataclass
class GeelyPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: "geely_ev_general_pt"})


class CANBUS:
  main_bus = 0


STEER_LOWPASS_ALPHA = math.exp(-2.0 * math.pi * 2.0 * 0.01)  # 2 Hz @ 100 Hz LKAS
LKAS_STEP = 1  # TX every control frame (DT_CTRL = 10 ms)

STEER_RELATED_INTERVENTION_RAW_MIN = 500
BRAKE_THRESHOLD = 0.01

PARSER_MSGS = [
  ("WHEELSPEED_1", 50),
  ("WHEELSPEED_2", 50),
  ("EPS", 100),
  ("PEDALS", 10),
  ("LKAS", 100),
  ("STEER_RELATED", 100),
]

GEELY_LKC_NOTE = CarFootnote(
  "Kommu Geely/Proton interface is under review; no reviewed vehicle safety mode is available yet.",
  Column.STEERING_TORQUE,
)


class Footnote(Enum):
  GEELY_NOTE = GEELY_LKC_NOTE


class CAR(Platforms):
  GEELY_GALAXY_E5 = GeelyPlatformConfig(
    [
      CarDocs(
        "Geely Galaxy E5 2025-26",
        "ALL",
        footnotes=[Footnote.GEELY_NOTE],
        support_type=SupportType.REVIEW,
      ),
      CarDocs(
        "Proton EMAS 7 2025-26",
        "ALL",
        footnotes=[Footnote.GEELY_NOTE],
        support_type=SupportType.REVIEW,
      ),
    ],
    CarSpecs(wheelbase=2.75, steerRatio=15.0),
  )


DBC = CAR.create_dbc_map()


def geely_steering_deg_sign(cp) -> float:
  """+1: OP +deg = left; matches EPS / LKAS DBC."""
  del cp
  return 1.0


class CarControllerParams:
  STEER_ANGLE_MAX = 120.0
  ANGLE_RATE_LIMIT_UP = ([0.0, 5.0, 15.0], [6.0, 4.0, 3.0])
  ANGLE_RATE_LIMIT_DOWN = ([0.0, 5.0, 15.0], [8.0, 6.0, 4.0])
  ANGLE_LIMITS = AngleSteeringLimits(STEER_ANGLE_MAX, ANGLE_RATE_LIMIT_UP, ANGLE_RATE_LIMIT_DOWN)

  def __init__(self, CP):
    del CP
