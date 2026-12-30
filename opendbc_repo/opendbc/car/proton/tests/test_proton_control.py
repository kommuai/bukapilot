from opendbc.car.proton.protoncan import proton_cruise_enabled, proton_should_send_acc_cmd


def test_proton_cruise_engagement_uses_request_signals():
  assert not proton_cruise_enabled(0, 0)
  assert proton_cruise_enabled(1, 0)
  assert proton_cruise_enabled(0, 1)
  assert proton_cruise_enabled(1, 1)


def test_inactive_longitudinal_control_does_not_send_acc_cmd():
  assert not proton_should_send_acc_cmd(False, False)
  assert proton_should_send_acc_cmd(True, False)
  assert proton_should_send_acc_cmd(False, True)
  assert proton_should_send_acc_cmd(True, True)
