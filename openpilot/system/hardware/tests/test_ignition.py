import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.dnga.values import CAR as DNGA
from opendbc.car.forced_car import get_fixed_fingerprint
from opendbc.car.perodua_qve.values import CAR as PERODUA_QVE
from opendbc.car.proton.values import CAR as PROTON
from openpilot.system.hardware.ignition import IgnitionResolver


def panda(line, can):
  return SimpleNamespace(pandaType=log.PandaState.PandaType.uno, ignitionLine=line, ignitionCan=can)


def can_event(*addresses):
  return SimpleNamespace(which=lambda: "can", can=[
    SimpleNamespace(src=0, address=address, dat=bytes(8)) for address in addresses
  ])


class TestIgnitionResolver(unittest.TestCase):
  def test_fixed_fingerprint_helper_resolves_current_car_name(self):
    params = SimpleNamespace(get=lambda key: PROTON.PROTON_X50 if key == "CarName" else None)
    self.assertEqual(PROTON.PROTON_X50, get_fixed_fingerprint(params))
    self.assertIsNone(get_fixed_fingerprint(SimpleNamespace(get=lambda _key: None)))

  def test_fixed_fingerprint_helper_only_converts_a_changed_selection(self):
    params = SimpleNamespace(get=lambda _key: "ignition-helper-cache-test")
    with patch("opendbc.car.forced_car.resolve_forced_car", return_value=PROTON.PROTON_X50) as resolve:
      self.assertEqual(PROTON.PROTON_X50, get_fixed_fingerprint(params))
      self.assertEqual(PROTON.PROTON_X50, get_fixed_fingerprint(params))
      resolve.assert_called_once()

  def test_unresolved_uses_line_or_can(self):
    resolver = IgnitionResolver()
    self.assertTrue(resolver.ignition_onroad([panda(False, True)]))
    self.assertTrue(resolver.ignition_onroad([panda(True, False)]))
    self.assertFalse(resolver.ignition_onroad([panda(False, False)]))

  def test_x50_uses_can_not_always_high_line(self):
    resolver = IgnitionResolver()
    resolver.car_fingerprint = PROTON.PROTON_X50
    self.assertFalse(resolver.ignition_onroad([panda(True, False)]))
    self.assertTrue(resolver.ignition_onroad([panda(True, True)]))

  def test_qve_uses_can(self):
    resolver = IgnitionResolver()
    resolver.car_fingerprint = PERODUA_QVE.PERODUA_QVE
    self.assertFalse(resolver.ignition_onroad([panda(True, False)]))
    self.assertTrue(resolver.ignition_onroad([panda(True, True)]))

  def test_generic_model_uses_line_or_can(self):
    resolver = IgnitionResolver()
    resolver.car_fingerprint = DNGA.PERODUA_MYVI
    self.assertTrue(resolver.ignition_onroad([panda(False, True)]))
    self.assertTrue(resolver.ignition_onroad([panda(True, False)]))
    self.assertFalse(resolver.ignition_onroad([panda(False, False)]))

  def test_auto_fingerprint_resets_after_disconnect(self):
    resolver = IgnitionResolver()
    resolver.car_fingerprint = PROTON.PROTON_X50
    resolver.reset_auto_fingerprint()
    self.assertIsNone(resolver.car_fingerprint)
    self.assertTrue(resolver.ignition_onroad([panda(False, True)]))

  def test_fingerprint_filters_each_bus_address_length_once(self):
    resolver = IgnitionResolver()
    with patch(
      "openpilot.system.hardware.ignition.eliminate_incompatible_cars",
      side_effect=lambda _msg, cars: cars,
    ) as matcher:
      resolver.observe_can([can_event(0x113), can_event(0x113), can_event(0x127)])
    self.assertEqual(2, matcher.call_count)

  def test_unset_fingerprint_resolves_x50_from_early_passive_can(self):
    resolver = IgnitionResolver()
    resolver.observe_can([can_event(0x113), can_event(0x127), can_event(0x260)])
    self.assertEqual(PROTON.PROTON_X50, resolver.car_fingerprint)

  def test_fixed_car_params_override_auto_fingerprint(self):
    resolver = IgnitionResolver()
    resolver.car_fingerprint = DNGA.PERODUA_MYVI
    resolver.observe_car_params(SimpleNamespace(
      carFingerprint=PROTON.PROTON_X50,
      fingerprintSource=car.CarParams.FingerprintSource.fixed,
      fuzzyFingerprint=False,
    ))
    self.assertFalse(resolver.ignition_onroad([panda(True, False)]))
    self.assertTrue(resolver.ignition_onroad([panda(True, True)]))

  def test_unsetting_fixed_fingerprint_keeps_previous_auto_as_fallback(self):
    resolver = IgnitionResolver()
    resolver.car_fingerprint = DNGA.PERODUA_MYVI
    resolver.set_fixed_fingerprint(PROTON.PROTON_X50)
    resolver.set_fixed_fingerprint(None)
    self.assertTrue(resolver.ignition_onroad([panda(True, False)]))
    self.assertIsNone(resolver.car_fingerprint)
    self.assertEqual(DNGA.PERODUA_MYVI, resolver.cached_fingerprint)

  def test_current_auto_car_params_replace_cached_fingerprint(self):
    resolver = IgnitionResolver()
    resolver.cached_fingerprint = PROTON.PROTON_X50
    resolver.observe_car_params(SimpleNamespace(carFingerprint=DNGA.PERODUA_MYVI, fingerprintSource=car.CarParams.FingerprintSource.can, fuzzyFingerprint=False))
    self.assertTrue(resolver.ignition_onroad([panda(True, False)]))
    self.assertEqual(DNGA.PERODUA_MYVI, resolver.car_fingerprint)
    self.assertIsNone(resolver.cached_fingerprint)

  def test_live_auto_fingerprint_replaces_cached_fingerprint(self):
    resolver = IgnitionResolver()
    resolver.cached_fingerprint = DNGA.PERODUA_MYVI
    resolver.observe_can([can_event(0x113), can_event(0x127), can_event(0x260)])
    self.assertEqual(PROTON.PROTON_X50, resolver.car_fingerprint)
    self.assertIsNone(resolver.cached_fingerprint)
    self.assertFalse(resolver.ignition_onroad([panda(True, False)]))

  def test_auto_fingerprint_cache_clears_after_disconnect(self):
    resolver = IgnitionResolver()
    resolver.cached_fingerprint = PROTON.PROTON_X50
    resolver.reset_auto_fingerprint()
    self.assertIsNone(resolver.cached_fingerprint)
    self.assertTrue(resolver.ignition_onroad([panda(True, False)]))


if __name__ == "__main__":
  unittest.main()
