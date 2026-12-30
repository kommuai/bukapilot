from dataclasses import dataclass, field
from enum import IntEnum, IntFlag

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, CarSpecs, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimitsVM, ISO_LATERAL_ACCEL
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts, SupportType
from opendbc.car.fw_query_definitions import FwQueryConfig


# Add extra tolerance for average banked road since safety doesn't have the roll
AVERAGE_ROAD_ROLL = 0.06  # ~3.4 degrees, 6% superelevation. higher actual roll lowers lateral acceleration


class CarControllerParams:
  STEER_STEP = 2  # Angle command is sent at 50 Hz

  # On a fault STEERING_TORQUE.LKS_PREPARED goes from 0 to 1.
  # STEERING_TORQUE.MAIN_TORQUE is saturated at -300 for around 900ms,
  # while the wheel sits 15-26 deg past the commanded TARGET_ANGLE.
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    390,  # deg
    # Vehicle model angle limits
    # Add extra tolerance for average banked road since safety doesn't have the roll
    MAX_LATERAL_ACCEL=ISO_LATERAL_ACCEL + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^2
    MAX_LATERAL_JERK=3.0 + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^3

    # limit angle rate to both prevent a fault and for low speed comfort
    MAX_ANGLE_RATE=5,  # deg/20ms frame
  )

  STEER_DRIVER_OVERRIDE = 10   # EPS torque threshold for soft override
  STEER_DRIVER_DISENGAGE = 30  # EPS torque threshold for hard disengage


@dataclass
class BydCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class BydPlatformConfig(PlatformConfig):
  """DBC and platform metadata for supported BYD KA2 variants."""


class CANBUS:
  main_bus = 0
  radar_bus = 1
  cam_bus = 2


class BydFlags(IntFlag):
  MPC_LKA = 1
  ACC_ON_ESC = 2


class MpcLkaCarControllerParams:
  """Legacy Song Plus MPC controller limits; available only as a dormant candidate."""

  STEER_MAX = 300
  STEER_DELTA_UP = 7
  STEER_DELTA_DOWN = 10
  STEER_DRIVER_ALLOWANCE = 68
  STEER_DRIVER_MULTIPLIER = 3
  STEER_DRIVER_FACTOR = 1
  STEER_ERROR_MAX = 50
  STEER_STEP = 2
  STEER_SOFTSTART_STEP = 6
  USE_STEERING_SPEED_LIMITER = False

  def __init__(self, CP):
    del CP


class LKASConfig(IntEnum):
  DISABLE = 0
  ALARM = 1
  LKA = 2
  ALARM_AND_LKA = 3


class CAR(Platforms):
  BYD_ATTO_3 = BydPlatformConfig(
    [BydCarDocs("BYD Atto 3 2022-25")],
    CarSpecs(wheelbase=2.72, steerRatio=16.0),
    {Bus.pt: "byd_general_pt", Bus.radar: "byd_radar_fd_generated"},
  )

  BYD_ATTO3_ULTRA = BydPlatformConfig(
    [BydCarDocs("BYD Atto 3 Ultra 2025-26")],
    CarSpecs(wheelbase=2.72, steerRatio=16.0),
    {Bus.pt: "byd_general_pt", Bus.radar: "byd_radar_fd_generated"},
  )

  BYD_M6 = BydPlatformConfig(
    [CarDocs("BYD M6 2024-26", "All", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=2.80, steerRatio=16.0),
    {Bus.pt: "byd_general_pt", Bus.radar: "byd_radar_fd_generated"},
  )
  BYD_SONG_PLUS_DMI_21 = BydPlatformConfig(
    [CarDocs("BYD Song Plus DMI 2021", "All", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=2.765, steerRatio=15.0),
    {Bus.pt: "byd_han_dmev_2020"}, flags=BydFlags.MPC_LKA | BydFlags.ACC_ON_ESC,
  )
  BYD_SEAL = BydPlatformConfig(
    [CarDocs("BYD Seal 2024-26", "All", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=2.92, steerRatio=16.0),
    {Bus.pt: "byd_general_pt", Bus.radar: "byd_radar_fd_generated"},
  )
  BYD_SEALION7 = BydPlatformConfig(
    [CarDocs("BYD Sealion 7 2024-26", "All", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=2.93, steerRatio=16.0),
    {Bus.pt: "byd_general_pt", Bus.radar: "byd_radar_fd_generated"},
  )
  BYD_SEAL6 = BydPlatformConfig(
    [CarDocs("BYD Seal 6 2025-26", "All", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=2.79, steerRatio=17.0),
    {Bus.pt: "byd_general_pt", Bus.radar: "byd_radar_seal6_fd_generated"},
  )
  BYD_SHARK = BydPlatformConfig(
    [CarDocs("BYD Shark 2024-26", "All", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=3.26, steerRatio=16.0),
    {Bus.pt: "byd_general_pt", Bus.radar: "byd_radar_fd_generated"},
  )
  # Camera-branch Sealion 8 DM-i is diagnostic-only until control is validated.
  BYD_SEALION8_DMI = BydPlatformConfig(
    [CarDocs("BYD Sealion 8 DM-i 2025-26", "DM-i FWD", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=2.95, steerRatio=16.0),
    {Bus.pt: "byd_general_pt"},
  )


FW_QUERY_CONFIG = FwQueryConfig(
  requests=[],
  fw_version_regex=b"",
)


DBC = CAR.create_dbc_map()
HUD_MULTIPLIER = 1.12
BYD_SEALION8_DMI_SAFETY_PARAM = 6
BYD_SEAL6_SAFETY_PARAM = 7
# Openpilot longitudinal uses these platform-specific acceleration multipliers.
ACCEL_MULT = {CAR.BYD_ATTO_3: 26, CAR.BYD_M6: 26, CAR.BYD_SEAL6: 23}
BYD_OP_LONG_PLATFORMS = tuple(ACCEL_MULT)
BYD_ATTO_STYLE_PLATFORMS = BYD_OP_LONG_PLATFORMS
# Sealion 8 keeps ACC on the PT bus; the other camera LKA ports read it on bus 2.
BYD_CAM_BUS_ACC_PLATFORMS = BYD_OP_LONG_PLATFORMS + (CAR.BYD_SEAL, CAR.BYD_SEALION7, CAR.BYD_SHARK, CAR.BYD_ATTO3_ULTRA)
BYD_SEAL6_STYLE_ACC_AVAILABLE_PLATFORMS = (CAR.BYD_SEAL6, CAR.BYD_ATTO3_ULTRA)
PLATFORM_CAM_LKA = BYD_CAM_BUS_ACC_PLATFORMS
PLATFORM_MPC_LKA = (CAR.BYD_SONG_PLUS_DMI_21,)

try:
  from openpilot.common.params import Params
except (ImportError, ModuleNotFoundError):
  class Params:
    def put(self, _key, _value):
      pass


BYD_DISTANCE_TO_PERSONALITY = {
  1: 0,  # 1 bar: aggressive
  2: 1,  # 2 bars: standard
  3: 2,  # 3 bars: relaxed
  4: 2,  # 4 bars: relaxed
}
BYD_PERSONALITY_DISTANCE_VALUES = frozenset(BYD_DISTANCE_TO_PERSONALITY)


def update_byd_distance_personality(params, prev_distance_val, distance_val, notify, disengage_notify=2):
  # Ignore signal clears on disengage and duplicate or unmapped values.
  if (
    distance_val not in BYD_PERSONALITY_DISTANCE_VALUES or
    prev_distance_val == distance_val or
    notify == disengage_notify
  ):
    return False

  params.put("LongitudinalPersonality", BYD_DISTANCE_TO_PERSONALITY[distance_val])
  return True


def step_byd_distance_personality(params, distance_val, direction):
  """Apply one distance-button press to the shared BYD distance/personality mapping."""
  if direction not in (-1, 1):
    return distance_val, False

  # The HUD can be blank before its first valid status. Treat that as the minimum bar.
  current_distance = distance_val if distance_val in BYD_PERSONALITY_DISTANCE_VALUES else 1
  next_distance = max(1, min(4, current_distance + direction))
  if next_distance == current_distance:
    return current_distance, False

  update_byd_distance_personality(params, current_distance, next_distance, notify=0)
  return next_distance, True
