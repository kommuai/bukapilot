import math
import numpy as np
import time
import wave
import os
import re
import subprocess


from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import Ratekeeper
from openpilot.common.params import Params
from openpilot.common.utils import retry
from openpilot.common.swaglog import cloudlog

from openpilot.system import micd
from openpilot.common.hardware import HARDWARE

SAMPLE_RATE = 48000
SAMPLE_BUFFER = 4096 # (approx 100ms)
MAX_VOLUME = 1.0
MIN_VOLUME = 0.1
ALERT_RAMP_TIME = 4 # seconds to ramp critical alerts to max volume
ALERT_MAX_TIME = 8 # seconds before critical alerts switch to the max sound
SELFDRIVE_STATE_TIMEOUT = 5 # 5 seconds
FILTER_DT = 1. / (micd.SAMPLE_RATE / micd.FFT_SAMPLES)

AMBIENT_DB = 22 # DB where MIN_VOLUME is applied
DB_SCALE = 30 # AMBIENT_DB + DB_SCALE is where MAX_VOLUME is applied

VOLUME_BASE = 20
if HARDWARE.get_device_type() == "tizi":
  AMBIENT_DB = 30
  VOLUME_BASE = 10
elif HARDWARE.get_device_type() == "ka2":
  # KA2 sound-pressure input currently reports 0 dB; keep alerts at full gain.
  MIN_VOLUME = MAX_VOLUME

AudibleAlert = log.SelfdriveState.AudibleAlert
params = Params()
# internal sound keys, not AudibleAlerts
CRITICAL_MAX = -1
DM_CRITICAL_MAX = -2


sound_list: dict[int, tuple[str, int | None, float]] = {
  # AudibleAlert, file name, play count (none for infinite)
  AudibleAlert.engage: ("engage.wav", 1, MAX_VOLUME),
  AudibleAlert.disengage: ("disengage.wav", 1, MAX_VOLUME),
  AudibleAlert.refuse: ("refuse.wav", 1, MAX_VOLUME),

  AudibleAlert.prompt: ("warning.wav", 1, MAX_VOLUME),
  AudibleAlert.promptRepeat: ("warning.wav", None, MAX_VOLUME),
  AudibleAlert.promptDistracted: ("dm_warning.wav", None, MAX_VOLUME),

  AudibleAlert.preAlert: ("pre_alert.wav", 1, MAX_VOLUME),

  AudibleAlert.warningSoft: ("critical.wav", None, MAX_VOLUME),
  AudibleAlert.warningImmediateSystem: ("critical.wav", None, MAX_VOLUME),
  AudibleAlert.warningImmediateUser: ("dm_critical.wav", None, MAX_VOLUME),
  CRITICAL_MAX: ("critical_max.wav", None, MAX_VOLUME),
  DM_CRITICAL_MAX: ("dm_critical_max.wav", None, MAX_VOLUME),
}

# critical alerts ramp up in volume, then switch to their max sound
critical_max_sounds = {
  AudibleAlert.warningSoft: CRITICAL_MAX,
  AudibleAlert.warningImmediateSystem: CRITICAL_MAX,
  AudibleAlert.warningImmediateUser: DM_CRITICAL_MAX,
}

def check_selfdrive_timeout_alert(sm):
  ss_missing = time.monotonic() - sm.recv_time['selfdriveState']

  if ss_missing > SELFDRIVE_STATE_TIMEOUT:
    if sm['selfdriveState'].enabled and (ss_missing - SELFDRIVE_STATE_TIMEOUT) < 10:
      return True

  return False


class Soundd:
  def __init__(self):
    self.load_sounds()

    self.current_alert = AudibleAlert.none
    self.current_sound = AudibleAlert.none
    self.current_sound_override: np.ndarray | None = None
    self.last_alert_type_name: str | None = None
    self.custom_refuse_sounds: dict[str, np.ndarray | None] = {}
    self.current_volume = MIN_VOLUME
    self.current_sound_frame = 0

    self.ramp_start_volume = MIN_VOLUME
    self.ramp_start_time = 0.

    self.selfdrive_timeout_alert = False
    self.pending_stop = False

    self.spl_filter_weighted = FirstOrderFilter(0, 2.5, FILTER_DT, initialized=False)

  def load_sounds(self):
    self.loaded_sounds: dict[int, np.ndarray] = {}

    # Load all sounds
    for sound in sound_list:
      filename, _, _ = sound_list[sound]

      with wave.open(BASEDIR + "/openpilot/selfdrive/assets/sounds/" + filename, 'r') as wavefile:
        assert wavefile.getnchannels() == 1
        assert wavefile.getsampwidth() == 2
        assert wavefile.getframerate() == SAMPLE_RATE

        length = wavefile.getnframes()
        self.loaded_sounds[sound] = np.frombuffer(wavefile.readframes(length), dtype=np.int16).astype(np.float32) / (2**16/2)

  def get_sound_data(self, frames): # get "frames" worth of data from the current alert sound, looping when required

    ret = np.zeros(frames, dtype=np.float32)

    if self.current_alert != AudibleAlert.none:
      num_loops = sound_list[self.current_alert][1]
      sound_data = self._current_sound_data()
      written_frames = 0

      current_sound_frame = self.current_sound_frame % len(sound_data)
      loops = self.current_sound_frame // len(sound_data)

      while written_frames < frames and (num_loops is None or loops < num_loops):
        available_frames = sound_data.shape[0] - current_sound_frame
        frames_to_write = min(available_frames, frames - written_frames)
        ret[written_frames:written_frames+frames_to_write] = sound_data[current_sound_frame:current_sound_frame+frames_to_write]
        written_frames += frames_to_write
        self.current_sound_frame += frames_to_write
        current_sound_frame = self.current_sound_frame % len(sound_data)
        loops = self.current_sound_frame // len(sound_data)
        if self.pending_stop and current_sound_frame == 0:
          self.current_alert = AudibleAlert.none
          self.pending_stop = False
          break

    return ret * self.current_volume

  def _current_sound_data(self) -> np.ndarray:
    return self.current_sound_override if self.current_sound_override is not None else self.loaded_sounds[self.current_sound]

  def _get_refuse_event_sound(self, alert_type_name: str | None) -> np.ndarray | None:
    if not alert_type_name:
      return None

    event_name = alert_type_name.split("/", 1)[0]
    if not event_name or os.path.basename(event_name) != event_name:
      return None
    if event_name not in self.custom_refuse_sounds:
      path = os.path.join(BASEDIR, "openpilot/selfdrive/assets/sounds/events", f"{event_name}.wav")
      sound_data = None
      if os.path.isfile(path):
        try:
          with wave.open(path, "r") as wavefile:
            if wavefile.getnchannels() == 1 and wavefile.getsampwidth() == 2 and wavefile.getframerate() == SAMPLE_RATE:
              sound_data = np.frombuffer(wavefile.readframes(wavefile.getnframes()), dtype=np.int16).astype(np.float32) / (2**15)
            else:
              cloudlog.warning(f"Incompatible event sound format: {path}")
        except (OSError, wave.Error) as e:
          cloudlog.warning(f"Unable to load event sound {path}: {e}")
      self.custom_refuse_sounds[event_name] = sound_data
    return self.custom_refuse_sounds[event_name]

  def callback(self, data_out: np.ndarray, frames: int, time, status) -> None:
    if status:
      cloudlog.warning(f"soundd stream over/underflow: {status}")
    data_out[:frames, 0] = self.get_sound_data(frames)

  def update_alert(self, new_alert, quiet_mode=False, alert_type_name=None):
    refuse_event_sound = self._get_refuse_event_sound(alert_type_name) if new_alert == AudibleAlert.refuse else None
    if quiet_mode:
      allowed = new_alert in {
        AudibleAlert.none,
        AudibleAlert.prompt,
        AudibleAlert.promptRepeat,
        AudibleAlert.promptDistracted,
        AudibleAlert.warningSoft,
        AudibleAlert.warningImmediateSystem,
        AudibleAlert.warningImmediateUser,
      } or (new_alert == AudibleAlert.refuse and refuse_event_sound is not None)
      if not allowed or (alert_type_name and "laneChangeBlocked" in alert_type_name):
        new_alert = AudibleAlert.none
        refuse_event_sound = None

    current_alert_played_once = self.current_alert == AudibleAlert.none or self.current_sound_frame >= len(self._current_sound_data())
    # let looping sounds finish the current loop instead of cutting off mid tone
    if new_alert == AudibleAlert.none and self.current_alert != AudibleAlert.none and sound_list[self.current_alert][1] is None:
      if current_alert_played_once:
        self.pending_stop = True
      else:
        self.current_alert = AudibleAlert.none
        self.current_sound_frame = 0
      return
    self.pending_stop = False
    alert_type_changed = new_alert == AudibleAlert.refuse and self.last_alert_type_name != alert_type_name
    if (self.current_alert != new_alert or alert_type_changed) and (new_alert != AudibleAlert.none or current_alert_played_once):
      if new_alert in critical_max_sounds:
        self.ramp_start_volume = self.current_volume
        self.ramp_start_time = time.monotonic()
      self.current_alert = new_alert
      self.current_sound = new_alert
      self.current_sound_override = refuse_event_sound if new_alert == AudibleAlert.refuse else None
      self.last_alert_type_name = alert_type_name if new_alert == AudibleAlert.refuse else None
      self.current_sound_frame = 0

  def get_audible_alert(self, sm, quiet_mode):
    if sm.updated['selfdriveState']:
      new_alert = sm['selfdriveState'].alertSound.raw
      self.update_alert(new_alert, quiet_mode, sm['selfdriveState'].alertType)
    elif check_selfdrive_timeout_alert(sm):
      self.update_alert(AudibleAlert.warningImmediateSystem, quiet_mode)
      self.selfdrive_timeout_alert = True
    elif self.selfdrive_timeout_alert:
      self.update_alert(AudibleAlert.none, quiet_mode)
      self.selfdrive_timeout_alert = False

  def calculate_volume(self, weighted_db):
    volume = ((weighted_db - AMBIENT_DB) / DB_SCALE) * (MAX_VOLUME - MIN_VOLUME) + MIN_VOLUME
    return math.pow(VOLUME_BASE, (np.clip(volume, MIN_VOLUME, MAX_VOLUME) - 1))

  @retry(attempts=10, delay=3)
  def get_stream(self, sd):
    # reload sounddevice to reinitialize portaudio
    sd._terminate()
    sd._initialize()
    device = micd.select_audio_device(sd, "output")
    cloudlog.info(f"soundd: selected PortAudio output {device}: {sd.query_devices(device)['name']}")
    return sd.OutputStream(device=device, channels=1, samplerate=SAMPLE_RATE, callback=self.callback, blocksize=SAMPLE_BUFFER)

  def soundd_thread(self):
    # sounddevice must be imported after forking processes
    import sounddevice as sd
    micd.patch_sounddevice(sd)

    sm = messaging.SubMaster(['selfdriveState', 'soundPressure'])

    with self.get_stream(sd) as stream:
      rk = Ratekeeper(20)

      cloudlog.info(f"soundd stream started: {stream.samplerate=} {stream.channels=} {stream.dtype=} {stream.device=}, {stream.blocksize=}")
      while True:
        sm.update(0)

        # freeze volume during alerts to avoid mic feedback increasing volume
        if sm.updated['soundPressure']:
          self.spl_filter_weighted.update(sm["soundPressure"].soundPressureWeightedDb)
          if self.current_alert == AudibleAlert.none:
            self.current_volume = self.calculate_volume(float(self.spl_filter_weighted.x))

        self.get_audible_alert(sm, params.get_bool("QuietMode"))

        if self.current_alert in critical_max_sounds:
          elapsed = time.monotonic() - self.ramp_start_time
          ramp_vol = float(np.interp(elapsed, [0, ALERT_RAMP_TIME], [self.ramp_start_volume, MAX_VOLUME]))
          self.current_volume = max(self.current_volume, ramp_vol)
          max_sound = critical_max_sounds[self.current_alert]
          if elapsed >= ALERT_MAX_TIME and self.current_sound != max_sound:
            self.current_sound = max_sound
            self.current_sound_frame = 0

        rk.keep_time()

        assert stream.active


def set_ka2_mixer_volume():
  try:
    with open("/proc/asound/cards") as cards_file:
      card_ids = [card_id.strip() for card_id in re.findall(r"^\s*\d+\s+\[([^\]]+)\]:", cards_file.read(), re.MULTILINE)]
  except OSError as e:
    cloudlog.warning(f"soundd: unable to inspect ALSA cards: {e}")
    return

  matching_cards = []
  for card_id in card_ids:
    result = subprocess.run(["amixer", "-c", card_id, "scontrols"], capture_output=True, text=True)
    controls = set(re.findall(r"Simple mixer control '([^']+)'", result.stdout))
    if {"PCM", "Speaker"}.issubset(controls):
      matching_cards.append(card_id)

  card_id = next((card for card in matching_cards if "es8388" in card.casefold()), matching_cards[0] if matching_cards else None)
  if card_id is None:
    cloudlog.warning("soundd: no ALSA card exposes both PCM and Speaker mixer controls")
    return

  for control, value in (("PCM", "100%"), ("Speaker", "on")):
    result = subprocess.run(["amixer", "-c", card_id, "sset", control, value], capture_output=True, text=True)
    if result.returncode != 0:
      cloudlog.warning(f"soundd: failed to set {card_id} {control}: {result.stderr.strip()}")


def main():
  s = Soundd()
  if HARDWARE.get_device_type() == "ka2":
    set_ka2_mixer_volume()
  s.soundd_thread()


if __name__ == "__main__":
  main()
