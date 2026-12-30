from opendbc.car.byd.values import CarControllerParams as BydSafetyControllerParams
from opendbc.car.lateral import AngleSteeringLimits, AngleSteeringLimitsVM


class CamLkaCarControllerParams:
  # Camera branch limits: angle is sent at 50 Hz.
  STEER_STEP = 2
  STEER_ANGLE_MAX = 220.0
  ANGLE_RATE_LIMIT_UP = ([0.0, 5.0, 15.0], [6.0, 4.0, 3.0])
  ANGLE_RATE_LIMIT_DOWN = ([0.0, 5.0, 15.0], [8.0, 6.0, 4.0])
  ANGLE_LIMITS = AngleSteeringLimits(STEER_ANGLE_MAX, ANGLE_RATE_LIMIT_UP, ANGLE_RATE_LIMIT_DOWN)


class CamLkaSafetyControllerParams:
  # The shared VM limiter additionally mirrors Panda's ISO accel/jerk envelope.
  STEER_STEP = BydSafetyControllerParams.STEER_STEP
  ANGLE_LIMITS = AngleSteeringLimitsVM(
    CamLkaCarControllerParams.STEER_ANGLE_MAX,
    MAX_LATERAL_ACCEL=BydSafetyControllerParams.ANGLE_LIMITS.MAX_LATERAL_ACCEL,
    MAX_LATERAL_JERK=BydSafetyControllerParams.ANGLE_LIMITS.MAX_LATERAL_JERK,
    MAX_ANGLE_RATE=BydSafetyControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE,
  )