from openpilot.selfdrive.modeld import helpers


def test_ka2_tinygrad_uses_opencl(monkeypatch):
  monkeypatch.setattr(helpers, "KA2", True)
  monkeypatch.setattr(helpers, "COMMA_HARDWARE", False)
  assert helpers.model_device() == "CL"


def test_comma_tinygrad_keeps_qcom(monkeypatch):
  monkeypatch.setattr(helpers, "KA2", False)
  monkeypatch.setattr(helpers, "COMMA_HARDWARE", True)
  assert helpers.model_device() == "QCOM"


def test_chestnut_device_is_unchanged(monkeypatch):
  monkeypatch.setattr(helpers, "KA2", True)
  monkeypatch.setattr(helpers, "COMMA_HARDWARE", False)
  assert helpers.model_device(chestnut=True) == "USB+AMD:LLVM"
