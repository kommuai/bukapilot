import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.byd.interface import BYD_CONTROL_PROFILES, CarInterface as BydCarInterface
from opendbc.car.byd.values import CAR as BYD_CAR, BYD_SEAL6_SAFETY_PARAM
from opendbc.car.chery.interface import CarInterface as CheryCarInterface
from opendbc.car.chery.values import CAR as CHERY_CAR
from opendbc.car.dnga.interface import CarInterface as DngaCarInterface
from opendbc.car.dnga.values import CAR as DNGA_CAR
from opendbc.car.perodua_qve.interface import CarInterface as PeroduaQveCarInterface
from opendbc.car.perodua_qve.values import CAR as QVE_CAR
from opendbc.car.proton.interface import CarInterface as ProtonCarInterface
from opendbc.car.proton.values import CAR as PROTON_CAR


class TestKommuPlatforms(unittest.TestCase):
  def test_byd_profiles_use_real_controllers(self):
    for candidate, profile in BYD_CONTROL_PROFILES.items():
      with self.subTest(candidate=candidate):
        cp = BydCarInterface.get_params(candidate, gen_empty_fingerprint(), [], False, False, False)
        self.assertEqual(cp.dashcamOnly, candidate == BYD_CAR.BYD_SEALION8_DMI)
        self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.byd)
        if candidate == BYD_CAR.BYD_SEAL6:
          self.assertEqual(cp.safetyConfigs[0].safetyParam, BYD_SEAL6_SAFETY_PARAM)
        elif candidate == BYD_CAR.BYD_M6:
          self.assertEqual(cp.safetyConfigs[0].safetyParam, 3)

        interface = BydCarInterface(cp)
        self.assertIs(interface.CS.__class__, profile.state_class)
        self.assertIs(interface.CC.__class__, profile.controller_class)

  def test_byd_diagnostic_sealion8_stays_dashcam(self):
    cp = BydCarInterface.get_params(BYD_CAR.BYD_SEALION8_DMI, gen_empty_fingerprint(), [], False, False, False)
    self.assertTrue(cp.dashcamOnly)

  def test_proton_safety_and_controller(self):
    cp = ProtonCarInterface.get_params(
      PROTON_CAR.PROTON_X50, gen_empty_fingerprint(), [], False, False, False)
    self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.proton)
    self.assertTrue(cp.openpilotLongitudinalControl)

  def test_chery_safety(self):
    cp = CheryCarInterface.get_params(
      CHERY_CAR.CHERY_OMODA_5, gen_empty_fingerprint(), [], False, False, False)
    self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.chery)
    self.assertFalse(cp.dashcamOnly)

  def test_dnga_supported_models_not_dashcam(self):
    for candidate in (DNGA_CAR.PERODUA_ALZA, DNGA_CAR.TOYOTA_VIOS):
      with self.subTest(candidate=candidate):
        cp = DngaCarInterface.get_params(candidate, gen_empty_fingerprint(), [], False, False, False)
        self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.dnga)
        self.assertFalse(cp.dashcamOnly)
        self.assertTrue(cp.openpilotLongitudinalControl)

  def test_perodua_qve_safety(self):
    cp = PeroduaQveCarInterface.get_params(
      QVE_CAR.PERODUA_QVE, gen_empty_fingerprint(), [], False, False, False)
    self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.peroduaQve)
    self.assertFalse(cp.dashcamOnly)


if __name__ == "__main__":
  unittest.main()
