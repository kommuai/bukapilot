from __future__ import annotations

from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.can_definitions import CanData
from opendbc.car.fingerprints import all_legacy_fingerprint_cars, eliminate_incompatible_cars
from opendbc.car.values import PLATFORMS
from opendbc.car.proton.values import CAR as PROTON
from opendbc.car.perodua_qve.values import CAR as PERODUA_QVE


class IgnitionResolver:
  # Diagnostic responses may appear only after startup and are not vehicle fingerprints.
  DIAGNOSTIC_ID_RANGE = range(0x700, 0x800)

  def __init__(self):
    self.fixed_fingerprint = None
    self.car_fingerprint = None
    self.cached_fingerprint = None
    self.candidates = self._new_candidates()
    self.seen_addrs: dict[int, set[int]] = {0: set(), 1: set()}
    self.seen_frames: dict[int, set[tuple[int, int]]] = {0: set(), 1: set()}

  @staticmethod
  def _new_candidates():
    cars = all_legacy_fingerprint_cars()
    return {0: cars, 1: cars.copy()}

  def set_fixed_fingerprint(self, fingerprint: str | None) -> None:
    if fingerprint == self.fixed_fingerprint:
      return
    self.cached_fingerprint = self.car_fingerprint or self.cached_fingerprint
    self.car_fingerprint = None
    self._reset_candidates()
    self.fixed_fingerprint = fingerprint

  def _reset_candidates(self) -> None:
    self.candidates = self._new_candidates()
    self.seen_addrs = {0: set(), 1: set()}
    self.seen_frames = {0: set(), 1: set()}

  def observe_car_params(self, car_params) -> None:
    fingerprint = car_params.carFingerprint
    if car_params.fuzzyFingerprint or fingerprint not in PLATFORMS:
      return

    if car_params.fingerprintSource == car.CarParams.FingerprintSource.fixed:
      self.set_fixed_fingerprint(fingerprint)
    elif self.fixed_fingerprint is None:
      self.car_fingerprint = fingerprint
      self.cached_fingerprint = None
      self.candidates.clear()

  def observe_can(self, events) -> None:
    if self.fixed_fingerprint is not None or self.car_fingerprint is not None:
      return

    for event in events:
      if event.which() == "can":
        self.observe_signatures((msg.src, msg.address, len(msg.dat)) for msg in event.can)

  def observe_signatures(self, signatures) -> None:
    for bus, address, data_length in signatures:
      self._observe_signature(bus, address, data_length)

  def _observe_signature(self, bus: int, address: int, data_length: int) -> None:
    if (self.fixed_fingerprint is not None or self.car_fingerprint is not None or bus not in self.candidates or
        address in self.DIAGNOSTIC_ID_RANGE or address >= 0x800):
      return

    candidate_cars = self.candidates[bus]
    signature = (address, data_length)
    seen_frames = self.seen_frames[bus]
    if not candidate_cars or signature in seen_frames:
      return

    seen_frames.add(signature)
    seen_addrs = self.seen_addrs[bus]
    seen_addrs.add(address)
    candidate_cars = eliminate_incompatible_cars(CanData(address, bytes(data_length), bus), candidate_cars)
    self.candidates[bus] = candidate_cars
    if len(candidate_cars) == 1 and len(seen_addrs) >= 3:
      self.car_fingerprint = candidate_cars[0]
      self.cached_fingerprint = None
      self.candidates.clear()

  def reset_auto_fingerprint(self) -> None:
    self.car_fingerprint = None
    self.cached_fingerprint = None
    self._reset_candidates()

  def ignition_onroad(self, panda_states) -> bool:
    fingerprint = self.fixed_fingerprint or self.car_fingerprint or self.cached_fingerprint
    if fingerprint in (PROTON.PROTON_X50, PERODUA_QVE.PERODUA_QVE):
      return any(state.ignitionCan for state in panda_states if state.pandaType != log.PandaState.PandaType.unknown)
    return any(state.ignitionLine or state.ignitionCan for state in panda_states
               if state.pandaType != log.PandaState.PandaType.unknown)
