#!/usr/bin/env python3
"""
Indicator LED Service (indicatord) — state-change only, uses process preemption for blink

- Subscribes to selfdriveState (active, alertType) and cabinCameraState (integLines for brightness).
- Only updates LEDs when (color, mode, rate) changes.
- Blink runs "indefinitely" (duration=600s) but is preempted instantly when the state changes.
- Not-running fallback to solid YELLOW if selfdriveState stalls or is unavailable.
"""

import time
import threading
from typing import Callable, Dict, Optional, Tuple

from openpilot.common.params import Params
from openpilot.common.hardware.ka2.status_led.status_led import set_led, set_rainbow, WS2812_SCRIPT_DEFAULT
from openpilot.cereal import log, messaging

StateTuple = Tuple[str, str, Optional[str], str]  # (color, mode, rate, brightness)
LOOP_INTERVAL_S = 1 / 40
AGNOS_UPDATE_STATE_PREFIX = "download and install OS "

class AlertLEDService:
    def __init__(
        self,
        *,
        ws_script: str = WS2812_SCRIPT_DEFAULT,
        brightness_min: int = 50,
        brightness_max: int = 200,
        integ_min: int = 100,
        integ_max: int = 892,
        not_running_brightness: str = "200",
        topic_cs: str = "selfdriveState",
        topic_dc: str = "cabinCameraState",
        topic_model: str = "modelV2",
        base_poll_ms: int = 500,
        overrides: Optional[Dict[str, Tuple[str, str, Optional[str]]]] = None,
        on_change: Optional[Callable[[bool, str, StateTuple], None]] = None,
        not_running_timeout_s: float = 1.0,
        debug: bool = False,
    ):
        self.ws_script = ws_script
        self.brightness_min = int(brightness_min)
        self.brightness_max = int(brightness_max)
        self.integ_min = int(integ_min)
        self.integ_max = int(integ_max)
        self.not_running_brightness = str(not_running_brightness)
        self.topic_cs = topic_cs
        self.topic_dc = topic_dc
        self.topic_model = topic_model
        self.base_poll_ms = max(1, int(base_poll_ms))
        self.overrides = {k.lower(): v for k, v in (overrides or {}).items()}
        self.on_change = on_change
        self.not_running_timeout_s = float(not_running_timeout_s)
        self.debug = debug

        self._stop = threading.Event()
        self._sm = messaging.SubMaster([self.topic_cs, self.topic_dc, self.topic_model])
        self._params = Params()

        self._last_key: Optional[Tuple[str, str, Optional[str]]] = None
        self._last_state: Optional[StateTuple] = None
        self._last_msg_time_cs: Optional[float] = None
        self._last_msg_time_model: Optional[float] = None
        self._lane_change_side: Optional[str] = None
        self._last_integ: int = (self.integ_min + self.integ_max) // 2
        self._last_active = False
        self._last_alert_type = "not_running"
        self._agnos_update_led_active = False

        # boot → not-running yellow (counts as a state)
        state = ("YELLOW", "solid", None, self.not_running_brightness)
        self._apply(state, active=False, alert_type="not_running", force=True)
        self._last_state = state
        self._last_key = (state[0], state[1], state[2])

    def stop(self):
        self._stop.set()

    @staticmethod
    def _lane_change_side_from(model_v2) -> Optional[str]:
        meta = getattr(model_v2, "meta", None)
        if meta is None:
            return None

        state = getattr(meta, "laneChangeState", log.LaneChangeState.off)
        if state not in (log.LaneChangeState.preLaneChange,
                         log.LaneChangeState.laneChangeStarting,
                         log.LaneChangeState.laneChangeFinishing):
            return None

        direction = getattr(meta, "laneChangeDirection", log.LaneChangeDirection.none)
        if direction == log.LaneChangeDirection.left:
            return "left"
        if direction == log.LaneChangeDirection.right:
            return "right"
        return None

    def _apply_lane_change_blink(self, side: str):
        a_mode, b_mode = ("blink_fast", "solid") if side == "right" else ("solid", "blink_fast")
        set_led("ORANGE", "ORANGE", mode="run", a_mode=a_mode, b_mode=b_mode, duration="600",
                brightness=str(self._map_integ_to_brightness_inverse(self._last_integ)),
                ws_script=self.ws_script, fire_and_forget=True)

    def run_forever(self):
        next_update = time.monotonic()
        while not self._stop.wait(max(0.0, next_update - time.monotonic())):
            next_update = time.monotonic() + LOOP_INTERVAL_S
            self._sm.update(self.base_poll_ms)
            now = time.monotonic()

            agnos_update_active = self._agnos_update_in_progress()
            update_just_finished = self._agnos_update_led_active and not agnos_update_active
            if agnos_update_active:
                if not self._agnos_update_led_active:
                    self._apply_rainbow()
                    self._agnos_update_led_active = True
            elif update_just_finished:
                # Let the normal state machine restore the previous LED state.
                self._agnos_update_led_active = False
                self._last_key = None

            if self._sm.updated[self.topic_model]:
                self._last_msg_time_model = now
                side = self._lane_change_side_from(self._sm[self.topic_model])
                if side != self._lane_change_side:
                    self._lane_change_side = side
                    if not agnos_update_active:
                        if side is None and self._last_state is not None:
                            self._apply(self._last_state, active=self._last_active,
                                        alert_type=self._last_alert_type, force=True)
                        elif side is not None:
                            self._apply_lane_change_blink(side)
            elif (self._lane_change_side is not None and self._last_msg_time_model is not None and
                  now - self._last_msg_time_model > self.not_running_timeout_s):
                self._lane_change_side = None
                if not agnos_update_active and self._last_state is not None:
                    self._apply(self._last_state, active=self._last_active,
                                alert_type=self._last_alert_type, force=True)

            if update_just_finished and self._lane_change_side is not None:
                self._apply_lane_change_blink(self._lane_change_side)
                self._last_key = ("lane_change", self._lane_change_side, None)

            if self._sm.updated[self.topic_dc]:
                dc = self._sm[self.topic_dc]
                v = getattr(dc, "integLines", None)
                if isinstance(v, (int, float)):
                    self._last_integ = int(v)

            if self._sm.updated[self.topic_cs]:
                cs = self._sm[self.topic_cs]
                self._last_msg_time_cs = now
                active = bool(getattr(cs, "active", False))
                alert_type = (getattr(cs, "alertType", "") or "")
                alert_status = getattr(cs, "alertStatus", log.SelfdriveState.AlertStatus.normal)
                alert_status = getattr(alert_status, "raw", alert_status)

                # Personality toggle is informational; keep current LED state unchanged.
                if alert_type.strip().lower() == "personalitychanged/warning":
                    if self.debug:
                        print("[indicatord] personalityChanged/warning -> keep previous LED state", flush=False)
                    continue

                color, mode, rate = self._classify_key(alert_type, active, alert_status)
                key = (color, mode, rate)
                brightness = str(self._map_integ_to_brightness_inverse(self._last_integ))
                desired: StateTuple = (color, mode, rate, brightness)
                self._last_state = desired
                self._last_active = active
                self._last_alert_type = alert_type

                if agnos_update_active:
                    # Keep recording the latest normal state, but let the rainbow
                    # own the LEDs until the AGNOS update state leaves progress.
                    self._last_key = key
                    continue

                if self._lane_change_side is not None:
                    self._last_key = key
                    continue

                if key != self._last_key:
                    self._apply(desired, active=active, alert_type=alert_type, force=True)
                    self._last_key = key
                    if self.on_change:
                        self._safe_on_change(active, alert_type, desired)
                else:
                    if self.debug:
                        print("[indicatord] CS updated but state unchanged", flush=False)

            # not-running fallback
            no_heartbeat = (self._last_msg_time_cs is None) or ((now - self._last_msg_time_cs) > self.not_running_timeout_s)
            if not agnos_update_active and self._lane_change_side is None and ((not self._sm.alive[self.topic_cs]) or no_heartbeat):
                key = ("YELLOW", "solid", None)
                if self._last_key != key:
                    state = ("YELLOW", "solid", None, self.not_running_brightness)
                    self._apply(state, active=False, alert_type="not_running", force=True)
                    self._last_state = state
                    self._last_key = key
                    if self.on_change:
                        self._safe_on_change(False, "not_running", state)

            if update_just_finished and self._last_key is None and self._last_state is not None:
                self._apply(self._last_state, active=self._last_active, alert_type=self._last_alert_type, force=True)
                self._last_key = (self._last_state[0], self._last_state[1], self._last_state[2])

    def _agnos_update_in_progress(self) -> bool:
        try:
            state = self._params.get("UpdaterState") or ""
            if isinstance(state, bytes):
                state = state.decode("utf-8", "replace")
            return str(state).startswith(AGNOS_UPDATE_STATE_PREFIX)
        except Exception:
            return False

    def _apply_rainbow(self) -> None:
        try:
            set_rainbow(ws_script=self.ws_script, fire_and_forget=True)
            if self.debug:
                print("[indicatord] AGNOS update -> rainbow", flush=False)
        except Exception as e:
            if self.debug:
                print(f"[indicatord] failed to show AGNOS rainbow: {e!r}", flush=False)

    # mapping: alert_type format is "eventName/eventType" (e.g. cameraMalfunction/permanent, wrongGear/noEntry)
    # Event types (ET): enable, noEntry, warning, userDisable, softDisable, immediateDisable, permanent
    #
    # LED behavior summary:
    #   GREEN solid:  enable (engage), active with no alert
    #   RED blink:    immediateDisable when active (critical take-over)
    #   RED solid:    immediateDisable when not active, critical permanent (malfunction, faulted, etc.)
    #   ORANGE blink: active softDisable, or an actionable userPrompt while active
    #   ORANGE solid: noEntry, inactive softDisable, normal-severity warnings
    #   BLUE solid:   startup, userDisable, inactive override, preEnable, low-priority permanent
    #   GREEN solid:  engaged state, including active lateral/longitudinal driver overrides
    #   YELLOW solid: not_running fallback (selfdriveState unavailable)
    def _classify_key(self, alert_type: str, active: bool, alert_status=None) -> Tuple[str, str, Optional[str]]:
        raw = (alert_type or "").strip()
        tl = raw.lower()
        parts = tl.split("/", 1)
        event_name = parts[0] if parts else ""
        event_type = parts[1] if len(parts) > 1 else ""

        if tl in self.overrides:
            color, mode, rate = self.overrides[tl]
            return (color, mode, rate)

        # enable (buttonEnable/enable, pcmEnable/enable) stays green.
        if event_type == "enable":
            return ("GREEN", "solid", None)

        # Use the current SelfdriveState severity fields for alerts whose event
        # names or event types changed in newer alert definitions.
        alert_status = getattr(alert_status, "raw", alert_status)
        critical_status = getattr(log.SelfdriveState.AlertStatus.critical, "raw", log.SelfdriveState.AlertStatus.critical)
        prompt_status = getattr(log.SelfdriveState.AlertStatus.userPrompt, "raw", log.SelfdriveState.AlertStatus.userPrompt)
        if alert_status == critical_status:
            return ("RED", "blink", "fast") if active else ("RED", "solid", None)

        # An engaged override remains green; inactive overrides are informational.
        if event_type in ("overridelateral", "overridelongitudinal"):
            return ("GREEN", "solid", None) if active else ("BLUE", "solid", None)

        # User-requested disengagement is intentional and should not keep blinking.
        if event_type == "userdisable":
            return ("BLUE", "solid", None)

        # Only prompt-severity alerts blink orange while active.
        # The untested-branch startup warning remains visible in the UI, but
        # does not drive the status LED orange.
        if event_name == "startupmaster" and event_type == "permanent":
            return ("BLUE", "solid", None)

        if alert_status == prompt_status:
            return ("ORANGE", "blink", "fast") if active else ("ORANGE", "solid", None)

        # Startup information without prompt severity remains blue.
        if "startup" in event_name:
            return ("BLUE", "solid", None)

        # --- Active (openpilot engaged) ---
        if active:
            if event_type == "immediatedisable":
                return ("RED", "blink", "fast")
            if event_type in ("softdisable", "userdisable"):
                return ("ORANGE", "blink", "fast")
            if event_type == "warning":
                return ("ORANGE", "solid", None)
            return ("GREEN", "solid", None)

        # --- Not active ---
        if event_type == "immediatedisable":
            return ("RED", "solid", None)
        if event_type in ("noentry", "softdisable"):
            return ("ORANGE", "solid", None)
        if event_type == "warning":
            return ("ORANGE", "solid", None)
        if event_type == "userdisable":
            return ("BLUE", "solid", None)

        # permanent: classify by event name (matches events.py EVENTS)
        if event_type == "permanent":
            if any(x in event_name for x in ("malfunction", "faulted", "error", "overheat", "outofspace",
                                             "relay", "accfaulted", "steerunavailable", "canerror", "canbus",
                                             "vehiclesensors", "sensorinvalid", "calibrationinvalid")):
                return ("RED", "solid", None)
            if any(x in event_name for x in ("dashcam", "calibration", "locationd", "paramsd",
                                             "unrecognized", "cameraframerate", "fan")):
                return ("ORANGE", "solid", None)
            return ("BLUE", "solid", None)

        # enable, preEnable, overrideLateral, overrideLongitudinal, or unknown
        return ("BLUE", "solid", None)

    def _map_integ_to_brightness_inverse(self, integ: int) -> int:
        if integ <= self.integ_min:
            return self.brightness_max
        if integ >= self.integ_max:
            return self.brightness_min
        t = (integ - self.integ_min) / (self.integ_max - self.integ_min)
        return int(round(self.brightness_max - t * (self.brightness_max - self.brightness_min)))

    def _apply(self, state: StateTuple, active: bool, alert_type: str, *, force: bool = False):
        color, mode, rate, brightness = state
        # For blink: set a long duration; preemption stops it on next state change
        kwargs = {"duration": "600"} if mode in ("blink", "run") else {}
        set_led(color, None, mode=mode, rate=rate, brightness=brightness,
                ws_script=self.ws_script, fire_and_forget=True, **kwargs)
        if self.debug:
            print(f"[indicatord]{' [FORCE]' if force else ''} -> {mode} {color} "
                  f"{('rate='+rate) if rate else ''} b={brightness}", flush=False)

    def _safe_on_change(self, active: bool, alert_type: str, state: StateTuple):
        try:
            self.on_change and self.on_change(active, alert_type, state)
        except Exception:
            pass

def main(*, debug: bool = False):
    svc = AlertLEDService(debug=debug)
    try:
        svc.run_forever()
    except KeyboardInterrupt:
        svc.stop()

if __name__ == "__main__":
    main(debug=False)
