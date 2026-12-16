import ast
from pathlib import Path


APPBRIDGED = Path(__file__).with_name("appbridged.py")


def remote_message_is_allowed():
  tree = ast.parse(APPBRIDGED.read_text())
  node = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "remote_message_is_allowed")
  namespace = {}
  exec(compile(ast.Module(body=[node], type_ignores=[]), str(APPBRIDGED), "exec"), namespace)
  return namespace["remote_message_is_allowed"]


def test_ka2_rejects_client_dev_mode_and_device_list_as_authorization():
  allowed = remote_message_is_allowed()
  dongle_id = "device-123"
  assert not allowed({"msgType": "formatSD", "devMode": True}, dongle_id, ka2=True)
  assert not allowed({"msgType": "update", "deviceList": [dongle_id]}, dongle_id, ka2=True)
  assert not allowed({"msgType": "remoteSupport", "devMode": True, "deviceList": [dongle_id]}, dongle_id, ka2=True)


def test_ka2_allows_only_read_only_channel_control_and_ack_messages():
  allowed = remote_message_is_allowed()
  assert allowed({"msgType": "curPage", "channel": 1}, "device-123", ka2=True)
  assert allowed({"msgType": "latestAck", "msgId": 1}, "device-123", ka2=True)
  assert not allowed({"msgType": "wifi", "action": "connect"}, "device-123", ka2=True)


def test_non_ka2_legacy_device_filter_is_unchanged():
  allowed = remote_message_is_allowed()
  assert allowed({"msgType": "settings", "devMode": True}, "device-123", ka2=False)
  assert allowed({"msgType": "settings", "deviceList": ["device-123"]}, "device-123", ka2=False)
  assert not allowed({"msgType": "settings", "deviceList": ["other"]}, "device-123", ka2=False)
