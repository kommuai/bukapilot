#!/usr/bin/env python3
from collections import defaultdict
import unittest
from types import SimpleNamespace

from opendbc.can import CANDefine
from opendbc.car import Bus
from opendbc.car.byd.carstate_cam_lka import CarState as CamLkaCarState
from opendbc.car.byd.carstate_mpc_lka import CarState as MpcLkaCarState
from opendbc.car.byd.values import (
  BYD_CAM_BUS_ACC_PLATFORMS,
  BYD_DISTANCE_TO_PERSONALITY,
  BydFlags,
  CAR,
  DBC,
  step_byd_distance_personality,
  update_byd_distance_personality,
)


def make_parser():
  return SimpleNamespace(
    vl=defaultdict(lambda: defaultdict(float)),
    ts_nanos=defaultdict(lambda: defaultdict(int)),
  )


class RecordingParams:
  def __init__(self):
    self.writes = []

  def put(self, key, value):
    self.writes.append((key, value))


class TestBydDistancePersonality(unittest.TestCase):
  def test_all_byd_dbc_distance_values_share_the_same_bar_encoding(self):
    expected = {1: "1BAR", 2: "2BAR", 3: "3BAR", 4: "4BAR"}
    dbcs = {DBC[car]["pt"] for car in CAR} | {"byd_atto3"}

    for dbc in sorted(dbcs):
      with self.subTest(dbc=dbc):
        message = CANDefine(dbc).dv["ACC_HUD_ADAS"]
        distance_name = next(name for name in ("SET_DISTANCE", "SetDistance") if name in message)
        self.assertEqual(expected, message[distance_name])
        notify_name = next((name for name in ("NOTIFY", "Notify") if name in message), None)
        if notify_name is None:
          self.assertEqual("byd_atto3", dbc)
          continue
        disengage = [value for value, label in message[notify_name].items() if label == "DISENGAGE"]
        expected_disengage = 8 if dbc == "byd_han_dmev_2020" else 2
        self.assertEqual([expected_disengage], disengage)

  def test_all_byd_carstate_paths_parse_the_distance_signal(self):
    for car in CAR:
      with self.subTest(car=car.name):
        if car == CAR.BYD_SONG_PLUS_DMI_21:
          cp = SimpleNamespace(carFingerprint=car, flags=BydFlags.ACC_ON_ESC)
          parsers = MpcLkaCarState.get_can_parsers(cp)
          selected_parser = parsers[Bus.pt]
        else:
          cp = SimpleNamespace(carFingerprint=car)
          parsers = CamLkaCarState.get_can_parsers(cp)
          selected_bus = Bus.cam if car in BYD_CAM_BUS_ACC_PLATFORMS else Bus.pt
          selected_parser = parsers[selected_bus]

        self.assertIn("ACC_HUD_ADAS", [state.name for state in selected_parser.message_states.values()])

  def test_direct_write_profiles_use_the_same_personality_mapping(self):
    expected = {1: 0, 2: 1, 3: 2, 4: 2}


    for car in CAR:
      if car == CAR.BYD_SEAL6:
        continue
      with self.subTest(car=car.name):
        pt = make_parser()
        cam = make_parser()
        if car == CAR.BYD_SONG_PLUS_DMI_21:
          cp = SimpleNamespace(carFingerprint=car, flags=BydFlags.ACC_ON_ESC, wheelSpeedFactor=1)
          cs = MpcLkaCarState(cp)
          distance_message = pt.vl["ACC_HUD_ADAS"]
          distance_name, notify_name = "SetDistance", "Notify"
          parsers = {Bus.pt: pt, Bus.cam: cam}
        else:
          cp = SimpleNamespace(carFingerprint=car, wheelSpeedFactor=1)
          cs = CamLkaCarState(cp)
          selected = cam if car in BYD_CAM_BUS_ACC_PLATFORMS else pt
          distance_message = selected.vl["ACC_HUD_ADAS"]
          distance_name, notify_name = "SET_DISTANCE", "NOTIFY"
          parsers = {Bus.pt: pt, Bus.cam: cam}

        cs.params = params = RecordingParams()
        distance_message[notify_name] = 0
        for distance, personality in expected.items():
          distance_message[distance_name] = distance
          cs.update(parsers)
          self.assertEqual(("LongitudinalPersonality", personality), params.writes[-1])

  def test_every_bar_maps_to_the_same_absolute_personality(self):
    params = RecordingParams()

    for prev_distance, distance, expected in (
      (1, 2, 1),
      (2, 3, 2),
      (3, 4, 2),
      (4, 3, 2),
      (3, 2, 1),
      (2, 1, 0),
    ):
      self.assertTrue(update_byd_distance_personality(params, prev_distance, distance, 0))
      self.assertEqual(("LongitudinalPersonality", expected), params.writes[-1])

    self.assertEqual({1: 0, 2: 1, 3: 2, 4: 2}, BYD_DISTANCE_TO_PERSONALITY)

  def test_first_valid_selection_after_clear_updates_personality(self):
    params = RecordingParams()

    self.assertTrue(update_byd_distance_personality(params, 0, 1, 0))
    self.assertTrue(update_byd_distance_personality(params, 0, 4, 0))
    self.assertEqual([
      ("LongitudinalPersonality", 0),
      ("LongitudinalPersonality", 2),
    ], params.writes)

  def test_ignores_invalid_unchanged_and_each_disengage_code(self):
    params = RecordingParams()

    self.assertFalse(update_byd_distance_personality(params, 1, 0, 2))
    self.assertFalse(update_byd_distance_personality(params, 1, 2, 2))
    self.assertFalse(update_byd_distance_personality(params, 1, 2, 8, disengage_notify=8))
    self.assertFalse(update_byd_distance_personality(params, 2, 2, 0))
    self.assertFalse(update_byd_distance_personality(params, 2, 5, 0))
    self.assertEqual([], params.writes)

  def test_cam_button_edges_survive_hud_clear_and_stale_feedback(self):
    cp = SimpleNamespace(carFingerprint=CAR.BYD_ATTO_3, wheelSpeedFactor=1)
    pt = make_parser()
    cam = make_parser()
    cs = CamLkaCarState(cp)
    cs.params = params = RecordingParams()
    parsers = {Bus.pt: pt, Bus.cam: cam}
    hud = cam.vl["ACC_HUD_ADAS"]
    buttons = pt.vl["PCM_BUTTONS"]

    hud["SET_DISTANCE"] = 1
    hud["NOTIFY"] = 0
    cs.update(parsers)
    self.assertEqual(("LongitudinalPersonality", 0), params.writes[-1])

    hud["SET_DISTANCE"] = 0
    hud["NOTIFY"] = 2
    cs.update(parsers)
    self.assertEqual(1, cs.distance_val)
    self.assertEqual(1, len(params.writes))

    buttons["INC_DISTANCE_BTN"] = 1
    cs.update(parsers)
    self.assertEqual(2, cs.distance_val)
    self.assertEqual(("LongitudinalPersonality", 1), params.writes[-1])
    cs.update(parsers)
    self.assertEqual(2, len(params.writes), "a held button must count only once")

    buttons["INC_DISTANCE_BTN"] = 0
    hud["SET_DISTANCE"] = 1
    hud["NOTIFY"] = 0
    cs.update(parsers)
    buttons["INC_DISTANCE_BTN"] = 1
    cs.update(parsers)
    self.assertEqual(3, cs.distance_val)
    self.assertEqual(("LongitudinalPersonality", 2), params.writes[-1])

    buttons["INC_DISTANCE_BTN"] = 0
    buttons["DEC_DISTANCE_BTN"] = 1
    cs.update(parsers)
    self.assertEqual(2, cs.distance_val)
    self.assertEqual(("LongitudinalPersonality", 1), params.writes[-1])

  def test_seal6_hud_gap_selects_an_absolute_personality(self):
    cp = SimpleNamespace(carFingerprint=CAR.BYD_SEAL6, wheelSpeedFactor=1)
    pt, cam = make_parser(), make_parser()
    cs = CamLkaCarState(cp)
    cs.params = params = RecordingParams()
    parsers = {Bus.pt: pt, Bus.cam: cam}
    hud = cam.vl["ACC_HUD_ADAS"]

    self.assertEqual([], list(cs.update(parsers).buttonEvents))
    for gap, personality in ((1, 0), (2, 1), (3, 2), (4, 2), (1, 0)):
      hud["SET_DISTANCE"] = gap
      self.assertEqual([], list(cs.update(parsers).buttonEvents))
      self.assertEqual(("LongitudinalPersonality", personality), params.writes[-1])

    hud["SET_DISTANCE"], hud["NOTIFY"] = 0, 2
    cs.update(parsers)
    hud["SET_DISTANCE"], hud["NOTIFY"] = 2, 2
    cs.update(parsers)
    hud["SET_DISTANCE"], hud["NOTIFY"] = 1, 0
    cs.update(parsers)
    self.assertEqual(5, len(params.writes))

  def test_song_plus_button_edges_use_the_shared_mapping(self):
    cp = SimpleNamespace(carFingerprint=CAR.BYD_SONG_PLUS_DMI_21, flags=BydFlags.ACC_ON_ESC, wheelSpeedFactor=1)
    pt = make_parser()
    cam = make_parser()
    cs = MpcLkaCarState(cp)
    cs.params = params = RecordingParams()
    parsers = {Bus.pt: pt, Bus.cam: cam}
    hud = pt.vl["ACC_HUD_ADAS"]
    buttons = pt.vl["PCM_BUTTONS"]

    hud["SetDistance"] = 1
    hud["Notify"] = 0
    cs.update(parsers)
    hud["SetDistance"] = 0
    hud["Notify"] = 8
    cs.update(parsers)
    buttons["BTN_AccDistanceIncrease"] = 1
    cs.update(parsers)
    self.assertEqual(("LongitudinalPersonality", 1), params.writes[-1])
    buttons["BTN_AccDistanceIncrease"] = 0
    cs.update(parsers)
    buttons["BTN_AccDistanceIncrease"] = 1
    cs.update(parsers)
    self.assertEqual(("LongitudinalPersonality", 2), params.writes[-1])

  def test_button_step_clamps_to_supported_bars(self):
    params = RecordingParams()
    distance, changed = step_byd_distance_personality(params, 1, -1)
    self.assertEqual((1, False), (distance, changed))
    distance, changed = step_byd_distance_personality(params, 4, 1)
    self.assertEqual((4, False), (distance, changed))
    distance, changed = step_byd_distance_personality(params, 3, -1)
    self.assertEqual((2, True), (distance, changed))
    self.assertEqual(("LongitudinalPersonality", 1), params.writes[-1])


if __name__ == "__main__":
  unittest.main()
