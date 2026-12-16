import importlib
import sys
import types
from types import SimpleNamespace

import msgpack


def _import_bridge_modules():
  """Load appbridge code with host-only BlueZ/DBus import stubs."""
  replacements = {}

  def replace_module(name, module):
    replacements[name] = sys.modules.get(name)
    sys.modules[name] = module

  bluezero = types.ModuleType("bluezero")
  bluezero.adapter = SimpleNamespace(Adapter=object)
  bluezero.peripheral = SimpleNamespace(Peripheral=object)
  replace_module("bluezero", bluezero)

  dbus = types.ModuleType("dbus")
  dbus.__path__ = []
  mainloop = types.ModuleType("dbus.mainloop")
  mainloop.__path__ = []
  glib = types.ModuleType("dbus.mainloop.glib")
  glib.threads_init = lambda: None
  dbus.mainloop = mainloop
  mainloop.glib = glib
  replace_module("dbus", dbus)
  replace_module("dbus.mainloop", mainloop)
  replace_module("dbus.mainloop.glib", glib)

  try:
    ble_helper = importlib.import_module("openpilot.selfdrive.appbridged.ble_helper")
    appbridged = importlib.import_module("openpilot.selfdrive.appbridged.appbridged")
    return ble_helper, appbridged
  finally:
    for name, previous in replacements.items():
      if previous is None:
        sys.modules.pop(name, None)
      else:
        sys.modules[name] = previous


ble_helper, appbridged = _import_bridge_modules()


class CapturingCharacteristic:
  def __init__(self):
    self.frames = []

  def set_value(self, value):
    self.frames.append(value)


class FakeAdapter:
  @staticmethod
  def available():
    return [SimpleNamespace(address="adapter-address")]


class FakePeripheral:
  def __init__(self, address, **_kwargs):
    self.address = address

  def add_service(self, **_kwargs):
    pass

  def add_characteristic(self, **_kwargs):
    pass


class ParamsStub:
  def get_bool(self, _key):
    return False


def make_ka2_ble(monkeypatch):
  monkeypatch.setattr(ble_helper, "KA2", True)
  monkeypatch.setattr(ble_helper, "sleep", lambda _seconds: None)
  monkeypatch.setattr(ble_helper.subprocess, "run", lambda *_args, **_kwargs: None)
  monkeypatch.setattr(ble_helper, "adapter", SimpleNamespace(Adapter=FakeAdapter))
  monkeypatch.setattr(ble_helper, "peripheral", SimpleNamespace(Peripheral=FakePeripheral))
  ble = ble_helper.BLEBridge()
  ble.tx_char = CapturingCharacteristic()
  return ble


def make_app_bridge(ble, monkeypatch):
  monkeypatch.setattr(appbridged, "KA2", True)
  monkeypatch.setattr(appbridged, "params", ParamsStub())
  app = appbridged.AppBridge.__new__(appbridged.AppBridge)
  app.ble = ble
  app._ka2_commands_blocked_logged = False
  app.send_channel = None
  app.send_car_names_cnt = -1
  app._latest_ack_supported = False
  app._latest_inflight_msg_ids = []
  return app


def test_ka2_constructor_defaults_to_closed_tx_and_channel_selection_is_rejected(monkeypatch):
  ble = make_ka2_ble(monkeypatch)
  assert ble._require_authenticated_peer
  assert not ble._peer_authenticated
  assert ble._authenticated_peer_address is None
  ble.on_connect(SimpleNamespace(address="unauthenticated-phone"))
  assert not ble._peer_authenticated

  app = make_app_bridge(ble, monkeypatch)
  channel_activated = []
  app.video_handler = SimpleNamespace(on_channel_active=lambda: channel_activated.append(True))
  payload = msgpack.packb({"msgType": "curPage"}, use_bin_type=True)
  assert app.handle_send_channel((appbridged.CHANNEL_VIDEO, payload)) is None
  ble.on_write(payload, {})
  assert ble.read() is None
  assert app.send_channel is None
  assert channel_activated == []
  assert ble.tx_char.frames == []


def test_default_background_navigation_and_raw_or_chunked_frames_are_suppressed(monkeypatch):
  ble = make_ka2_ble(monkeypatch)
  ble.on_connect(SimpleNamespace(address="unauthenticated-phone"))
  app = make_app_bridge(ble, monkeypatch)
  nav_attempted = []

  def nav_status(out, _is_offroad):
    out["navActive"] = True
    nav_attempted.append(True)
    return True

  app._nav_ble_status = nav_status
  app.send_background_nav_message(is_metric=True)
  ble.send(b"raw application payload")
  assert ble.chunk_and_send(appbridged.CHANNEL_SETTINGS, b"settings payload") is None
  assert ble.chunk_and_send(appbridged.CHANNEL_VIDEO, b"video keepalive") is None

  assert nav_attempted == [True]
  assert ble.tx_char.frames == []
  assert ble._counters == {}


def test_disconnect_clears_peer_authorization_state(monkeypatch):
  ble = make_ka2_ble(monkeypatch)
  ble.on_connect(SimpleNamespace(address="peer-a"))
  # Even if internal state is stale or mismatched, the current peer cannot TX.
  ble._peer_authenticated = True
  ble._authenticated_peer_address = "peer-b"
  assert not ble._app_payload_allowed()

  ble.on_disconnect("adapter-address", "peer-a")
  assert not ble.connected
  assert not ble._peer_authenticated
  assert ble._connected_peer_address is None
  assert ble._authenticated_peer_address is None


def test_malformed_msgpack_shapes_and_msg_types_are_dropped_without_state_change(monkeypatch):
  ble = make_ka2_ble(monkeypatch)
  app = make_app_bridge(ble, monkeypatch)
  malformed_messages = [
    [],
    7,
    {"other": True},
    {"msgType": []},
    {"msgType": {}},
    {"msgType": 7},
    {"msgType": None},
    {"msgType": "curPage", "deviceList": ["device-123"]},
    {"msgType": "formatSD", "devMode": True},
  ]

  for message in malformed_messages:
    payload = msgpack.packb(message, use_bin_type=True)
    assert app.handle_send_channel((appbridged.CHANNEL_SETTINGS, payload)) is None
    assert app.send_channel is None
  assert ble.tx_char.frames == []


def test_msg_type_shape_is_checked_before_legacy_non_ka2_authorization():
  allow = appbridged.remote_message_is_allowed
  assert allow({"msgType": "settings", "devMode": True}, "device-123", ka2=False)
  assert allow({"msgType": "settings", "deviceList": ["device-123"]}, "device-123", ka2=False)
  assert not allow({"msgType": ["settings"], "devMode": True}, "device-123", ka2=False)
