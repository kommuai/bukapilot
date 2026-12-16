import importlib
import os
import threading


def test_ka2_marker_selects_ka2_when_agnos_is_also_present(monkeypatch):
  hardware = importlib.import_module("openpilot.common.hardware")
  isfile = os.path.isfile
  exists = os.path.exists

  try:
    with monkeypatch.context() as m:
      m.setattr(os.path, "isfile", lambda path: path == "/AGNOS" or isfile(path))
      m.setattr(os.path, "exists", lambda path: path == "/KA2" or exists(path))

      hardware = importlib.reload(hardware)
      assert hardware.AGNOS is True
      assert hardware.KA2 is True
      assert hardware.COMMA_HARDWARE is False
      assert hardware.PC is False
      assert hardware.HARDWARE.__class__.__name__ == "HardwareKa2"
  finally:
    importlib.reload(hardware)


def test_sd_format_state_prevents_duplicate_format_request():
  from openpilot.common.hardware.ka2.hardware import HardwareKa2

  ka2 = HardwareKa2.__new__(HardwareKa2)
  ka2._sd_lock = threading.Lock()
  ka2._sd_formatting = True

  assert ka2.is_sd_formatting()
  assert ka2.sd_status() == "Formatting SD card"
  assert ka2.format_sd() is False
