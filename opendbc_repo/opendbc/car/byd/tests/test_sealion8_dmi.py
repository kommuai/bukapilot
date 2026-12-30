#!/usr/bin/env python3
import unittest
from collections import defaultdict
import sys
import types
from types import SimpleNamespace

from opendbc.car import structs

# The no-output controller test never calls SngHelper.lead_ready(), but importing
# the controller imports cereal.messaging. Allow this focused unit test to run in
# environments where the native msgq extension has not been built.
try:
  import cereal.messaging  # noqa: F401
except ModuleNotFoundError as exc:
  if exc.name not in ("cereal", "msgq.ipc_pyx"):
    raise
  cereal = types.ModuleType("cereal")
  messaging = types.ModuleType("cereal.messaging")
  messaging.SubMaster = lambda *_args, **_kwargs: None
  cereal.messaging = messaging
  sys.modules["cereal"] = cereal
  sys.modules["cereal.messaging"] = messaging

from opendbc.car import Bus
from opendbc.car.byd.carcontroller_cam_lka import CarController
from opendbc.car.byd.carstate_cam_lka import CarState
from opendbc.car.byd.interface import CarInterface
from opendbc.car.byd.values import CAR, CANBUS, DBC, BYD_SEALION8_DMI_SAFETY_PARAM


class TestSealion8Dmi(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.CP = CarInterface.get_params(CAR.BYD_SEALION8_DMI, {}, [], False, False, False)

  def test_dmi_state_fields_decode(self):
    pt = SimpleNamespace(vl=defaultdict(lambda: defaultdict(float)))
    pt.ts_nanos = defaultdict(lambda: defaultdict(int))
    cam = SimpleNamespace(vl=defaultdict(lambda: defaultdict(float)))

    pt.vl["DRIVE_STATE"]["GEAR"] = 4
    pt.vl["DRIVE_STATE"]["RAW_THROTTLE"] = 7
    pt.vl["METER_CLUSTER"]["SEATBELT_DRIVER"] = 1
    pt.vl["PEDAL"]["POWER_MODE"] = 1
    pt.vl["PEDAL"]["DRIVE_MODE"] = 3
    pt.vl["PEDAL"]["STILL_GENERATOR"] = 1
    pt.vl["ECM"]["ENG_RPM"] = 875.0
    pt.vl["EPB_NG"]["EPB_ACTIVE"] = 2
    pt.vl["EPB_NG"]["EPB_STATUS"] = 3
    pt.vl["ESC"]["VEHICLE_SPEED"] = 47.27
    pt.vl["IPB"]["BRAKE_PRESSED"] = 1
    pt.ts_nanos["IPB"]["BRAKE_PRESSED"] = 1
    pt.vl["PEDAL_PRESSED"]["PEDAL_PRESSED_ACTIVE_LOW"] = 1
    pt.ts_nanos["PEDAL_PRESSED"]["PEDAL_PRESSED_ACTIVE_LOW"] = 1
    pt.vl["ACCEL_SENSOR"]["LATERAL"] = -0.1
    pt.vl["ACC_AEB"]["PAYLOAD"] = 123456
    pt.vl["ACCEL_SENSOR"]["LONGITUDE"] = 0.25
    pt.vl["ACC_HUD_ADAS"]["ERROR"] = 3
    pt.vl["ACC_HUD_ADAS"]["SET_SPEED"] = 59
    pt.vl["ACC_HUD_ADAS"]["AEB"] = 1
    pt.vl["ACC_HUD_ADAS"]["FCW"] = 1
    pt.vl["ACC_HUD_ADAS"]["SET_DISTANCE"] = 2
    pt.vl["ACC_HUD_ADAS"]["HAS_LEAD"] = 1
    pt.vl["ACC_HUD_ADAS"]["LEAD_DISTANCE"] = 4
    pt.vl["ACC_HUD_ADAS"]["TOO_CLOSE"] = 1
    pt.vl["ACC_HUD_ADAS"]["CRUISE_STATE"] = 8
    pt.vl["ACC_HUD_ADAS"]["ACC_ON1"] = 1
    pt.vl["ACC_HUD_ADAS"]["ACC_ON2"] = 1
    pt.vl["ACC_HUD_ADAS"]["ACC_CONTROLLABLE_AND_ON"] = 1
    pt.vl["ACC_HUD_ADAS"]["OVERRIDE"] = 1
    pt.vl["ACC_CMD"]["ACCEL_CMD"] = -3.0
    pt.vl["ACC_CMD"]["ACC_CONTROLLABLE_AND_ON"] = 1
    pt.vl["ACC_CMD"]["ACC_REQ_NOT_STANDSTILL"] = 1
    cam.vl["LKAS_HUD_ADAS"]["LKAS_ENABLED"] = 1
    cam.vl["LKAS_HUD_ADAS"]["STEER_ACTIVE_ACTIVE_LOW"] = 1
    cam.vl["LKAS_HUD_ADAS"]["HAND_ON_WHEEL_WARNING"] = 1
    cam.vl["LKAS_HUD_ADAS"]["LSS_STATE"] = 2
    cam.vl["STEERING_MODULE_ADAS"]["EPS_OK"] = 1
    cam.vl["STEERING_MODULE_ADAS"]["STEER_REQ"] = 1
    pt.vl["STALKS"]["EPB_ACTIVE"] = 1
    pt.vl["YAW_SENSOR"]["YAW_RATE"] = 0.05
    pt.vl["STEER_MODULE_2"]["DRIVER_EPS_TORQUE"] = 12

    cs = CarState(self.CP)
    out = cs.update({Bus.pt: pt, Bus.cam: cam})

    self.assertAlmostEqual(0.25, out.aEgo)
    self.assertTrue(out.parkingBrake)
    self.assertTrue(out.brakePressed)
    self.assertFalse(out.steeringPressed)
    self.assertTrue(out.stockLkas)
    self.assertAlmostEqual(0.05, out.yawRate)
    self.assertTrue(out.stockAeb)
    self.assertTrue(out.stockFcw)

    pt.vl["IPB"]["BRAKE_PRESSED"] = 0
    pt.vl["PEDAL_PRESSED"]["PEDAL_PRESSED_ACTIVE_LOW"] = 0
    self.assertTrue(CarState(self.CP).update({Bus.pt: pt, Bus.cam: cam}).brakePressed)

  def test_diagnostic_profile_cannot_send_control_frames(self):
    self.assertTrue(self.CP.dashcamOnly)
    self.assertFalse(self.CP.openpilotLongitudinalControl)
    self.assertEqual(structs.CarParams.SafetyModel.byd, self.CP.safetyConfigs[0].safetyModel)
    self.assertEqual(BYD_SEALION8_DMI_SAFETY_PARAM, self.CP.safetyConfigs[0].safetyParam)

    controller = CarController(DBC[CAR.BYD_SEALION8_DMI], self.CP)
    self.assertIsNone(controller.sng)
    control = structs.CarControl.new_message()
    control.enabled = True
    control.latActive = True
    control.longActive = True
    control.actuators.steeringAngleDeg = 5.0
    control.actuators.accel = 1.0

    _, sends = controller.update(control.as_reader(), None, 0)
    self.assertEqual([], sends)

  def test_sealion8_uses_captured_wheel_speed_and_status_buses(self):
    parsers = CarState.get_can_parsers(self.CP)
    self.assertIn("WHEEL_SPEED_ALT", [state.name for state in parsers[Bus.pt].message_states.values()])
    self.assertNotIn("WHEEL_SPEED", [state.name for state in parsers[Bus.pt].message_states.values()])
    self.assertEqual(CANBUS.main_bus, parsers[Bus.cam].bus)


if __name__ == "__main__":
  unittest.main()
