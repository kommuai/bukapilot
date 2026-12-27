import threading

from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import log, messaging
from openpilot.cereal.messaging import SubMaster, PubMaster
from openpilot.selfdrive.ui.soundd import SELFDRIVE_STATE_TIMEOUT, Soundd, check_selfdrive_timeout_alert
import numpy as np

AudibleAlert = log.SelfdriveState.AudibleAlert


class TestSoundd(OpenpilotTestCase):
  def _soundd_without_audio(self):
    soundd = Soundd.__new__(Soundd)
    soundd.loaded_sounds = {
      AudibleAlert.none: np.zeros(1, dtype=np.float32),
      AudibleAlert.refuse: np.array([0.25, 0.5], dtype=np.float32),
    }
    soundd.current_alert = AudibleAlert.none
    soundd.current_sound = AudibleAlert.none
    soundd.current_sound_override = None
    soundd.last_alert_type_name = None
    soundd.custom_refuse_sounds = {}
    soundd.current_volume = 1.0
    soundd.current_sound_frame = 0
    soundd.pending_stop = False
    soundd.ramp_start_volume = 1.0
    soundd.ramp_start_time = 0.0
    return soundd

  def test_quiet_mode_mutes_generic_refuse(self):
    soundd = self._soundd_without_audio()
    soundd.update_alert(AudibleAlert.refuse, quiet_mode=True)
    assert soundd.current_alert == AudibleAlert.none

  def test_quiet_mode_allows_per_event_refuse_sound(self):
    soundd = self._soundd_without_audio()
    soundd.update_alert(AudibleAlert.refuse, quiet_mode=True, alert_type_name="steerUnavailable/NoEntry")
    assert soundd.current_alert == AudibleAlert.refuse
    assert soundd.current_sound_override is not None
    assert np.any(soundd.get_sound_data(512))

  def test_quiet_mode_still_mutes_lane_change_blocked(self):
    soundd = self._soundd_without_audio()
    soundd.update_alert(AudibleAlert.refuse, quiet_mode=True, alert_type_name="steerUnavailable/laneChangeBlocked")
    assert soundd.current_alert == AudibleAlert.none

  def test_check_selfdrive_timeout_alert(self, mocker):
    sm = SubMaster(['selfdriveState'])
    pm = PubMaster(['selfdriveState'])

    cs = messaging.new_message('selfdriveState')
    cs.selfdriveState.enabled = True
    threading.Timer(0.01, pm.send, args=("selfdriveState", cs)).start()
    sm.update(100)
    assert sm.updated['selfdriveState']

    sm.recv_time['selfdriveState'] = 0
    clock = mocker.patch("openpilot.selfdrive.ui.soundd.time.monotonic", return_value=SELFDRIVE_STATE_TIMEOUT)
    assert not check_selfdrive_timeout_alert(sm)

    clock.return_value = SELFDRIVE_STATE_TIMEOUT + 0.1
    assert check_selfdrive_timeout_alert(sm)

    clock.return_value = SELFDRIVE_STATE_TIMEOUT + 10
    assert not check_selfdrive_timeout_alert(sm)

  # TODO: add test with micd for checking that soundd actually outputs sounds
