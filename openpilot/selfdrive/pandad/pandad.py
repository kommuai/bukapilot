#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from panda import FW_PATH, McuType, Panda, PandaDFU
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog

KA2 = os.path.isfile("/KA2")
PANDA_WAIT_S = 10 if KA2 else 1
KA2_RECOVERY_STATE = "/data/pandad_ka2_recovery_state.json"
KA2_BOOTSTUB_MARKER = "/data/pandad_ka2_bootstub.json"
KA2_BACKOFF_S = (30, 120, 600)
KA2_MAX_ATTEMPTS = len(KA2_BACKOFF_S)
VERSION_RE = re.compile(rb"(?:DEV|RELEASE)-[A-Za-z0-9][A-Za-z0-9._-]*")
_last_ka2_log = 0.0


def _ensure_ka2_firmware_built():
  panda_dir = os.path.join(BASEDIR, "panda")
  version_path = os.path.join(FW_PATH, "version")
  config_path = os.path.join(FW_PATH, "ka2_firmware_build.json")
  try:
    commit = subprocess.check_output(
      ["git", "-C", panda_dir, "rev-parse", "--short=8", "HEAD"],
      text=True, stderr=subprocess.PIPE, timeout=5,
    ).strip()
  except Exception as e:
    raise RuntimeError(f"cannot determine Panda firmware source revision: {e}") from e
  build_type = "RELEASE" if os.getenv("RELEASE") else "DEBUG"
  expected_version = f"DEV-{commit}-{build_type}"

  try:
    with open(version_path, encoding="utf-8") as f:
      current_version = f.read().strip()
  except FileNotFoundError:
    current_version = ""
  try:
    with open(config_path, encoding="utf-8") as f:
      config = json.load(f)
  except FileNotFoundError:
    config = None
  except json.JSONDecodeError as e:
    raise RuntimeError(f"KA2 Panda build configuration is corrupt: {e}") from e
  if current_version == expected_version:
    if config is None or (config.get("version") == expected_version and config.get("ka2_ldo") is True):
      return

  scons = os.path.join(BASEDIR, ".venv", "bin", "scons")
  if not os.path.isfile(scons):
    scons = shutil.which("scons")
  if scons is None and os.path.isfile("/usr/local/venv/bin/scons"):
    scons = "/usr/local/venv/bin/scons"
  if scons is None:
    raise RuntimeError("scons is required to build the current KA2 Panda firmware")
  targets = [
    "panda/board/obj/panda_h7.bin.signed",
    "panda/board/obj/bootstub.panda_h7.bin",
  ]
  result = subprocess.run(
    [scons, "-C", BASEDIR, *targets],
    env={**os.environ, "PWD": BASEDIR},
    capture_output=True, text=True, timeout=1200, check=False,
  )
  if result.returncode != 0:
    output = (result.stdout + "\n" + result.stderr)[-4000:]
    raise RuntimeError(f"KA2 Panda firmware build failed: {output}")


def _firmware_artifacts():
  if not os.path.isfile("/KA2"):
    raise RuntimeError("KA2 marker missing; refusing internal Panda firmware flash")
  if shutil.which("dfu-util") is None or shutil.which("lsusb") is None:
    raise RuntimeError("dfu-util and lsusb are required for KA2 USB ROM recovery")
  if not os.path.isfile(os.path.join(BASEDIR, "panda", "scripts", "reflash_internal_panda.py")):
    raise RuntimeError("KA2 ROM recovery helper is missing")

  sudo = subprocess.run(["sudo", "-n", "true"], capture_output=True, text=True, timeout=2, check=False)
  if sudo.returncode != 0:
    raise RuntimeError("noninteractive sudo is required for KA2 ROM recovery")

  _ensure_ka2_firmware_built()

  cfg = McuType.H7.config
  app_path = os.path.join(FW_PATH, cfg.app_fn)
  bootstub_path = os.path.join(FW_PATH, cfg.bootstub_fn)
  with open(app_path, "rb") as f:
    app = f.read()
  with open(bootstub_path, "rb") as f:
    bootstub = f.read()

  app_sha = hashlib.sha256(app).hexdigest()
  boot_sha = hashlib.sha256(bootstub).hexdigest()
  if not 128 < len(app) < sum(cfg.sector_sizes[1:7]):
    raise RuntimeError(f"unsafe signed H7 app size: {len(app)}")
  if not 0 < len(bootstub) <= cfg.sector_sizes[0]:
    raise RuntimeError(f"unsafe H7 bootstub size: {len(bootstub)}")
  signature = Panda.get_signature_from_firmware(app_path)
  if len(signature) != 128 or signature in (b"\x00" * 128, b"\xff" * 128):
    raise RuntimeError("signed app signature is missing or blank")
  app_version_match = VERSION_RE.search(app)
  boot_version_match = VERSION_RE.search(bootstub)
  if app_version_match is None or boot_version_match is None:
    raise RuntimeError("firmware version marker is missing")
  app_version = app_version_match.group().decode()
  boot_version = boot_version_match.group().decode()
  if app_version != boot_version:
    raise RuntimeError(f"app/bootstub build versions differ: {app_version} / {boot_version}")
  version_path = os.path.join(FW_PATH, "version")
  with open(version_path, encoding="utf-8") as f:
    build_version = f.read().strip()
  if app_version != build_version:
    raise RuntimeError(f"firmware images do not match build version: {app_version} / {build_version}")
  build_config_path = os.path.join(FW_PATH, "ka2_firmware_build.json")
  try:
    with open(build_config_path, encoding="utf-8") as f:
      build_config = json.load(f)
  except FileNotFoundError:
    build_config = None  # Older builds predate the explicit LDO build stamp.
  if build_config is not None and (
      build_config.get("ka2_ldo") is not True or build_config.get("version") != build_version):
    raise RuntimeError("built Panda firmware is not verified for the current KA2 LDO configuration")
  return {
    "app_path": app_path, "app_size": len(app), "app_sha": app_sha,
    "app_version": app_version, "bootstub_path": bootstub_path,
    "bootstub_size": len(bootstub), "bootstub_sha": boot_sha,
    "bootstub_version": boot_version,
  }


def _write_json(path, data):
  temp = f"{path}.{os.getpid()}.tmp"
  with open(temp, "w", encoding="utf-8") as f:
    json.dump(data, f, sort_keys=True)
    f.flush()
    os.fsync(f.fileno())
  os.chmod(temp, 0o600)
  os.replace(temp, path)


def _read_json(path):
  try:
    with open(path, encoding="utf-8") as f:
      return json.load(f)
  except FileNotFoundError:
    return None


def _clear_retry_state():
  try:
    os.unlink(KA2_RECOVERY_STATE)
  except FileNotFoundError:
    pass


def _bootstub_marker_matches(serial, artifacts):
  try:
    marker = _read_json(KA2_BOOTSTUB_MARKER)
    return (marker is not None and marker.get("serial") == serial and
            marker.get("bootstub_sha") == artifacts["bootstub_sha"])
  except Exception:
    cloudlog.exception("KA2: invalid bootstub verification marker")
    return False


def _save_bootstub_marker(serial, artifacts):
  _write_json(KA2_BOOTSTUB_MARKER, {
    "serial": serial,
    "bootstub_sha": artifacts["bootstub_sha"],
    "bootstub_version": artifacts["bootstub_version"],
    "verified_at": int(time.time()),
  })


def _state_fingerprint(state, artifacts):
  value = {
    "kind": state["kind"], "serial": state.get("serial"),
    "version": state.get("version"),
    "app_sha": artifacts["app_sha"], "bootstub_sha": artifacts["bootstub_sha"],
  }
  return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


def _reserve_recovery_attempt(fingerprint):
  try:
    state = _read_json(KA2_RECOVERY_STATE) or {}
  except Exception as e:
    raise RuntimeError(f"KA2 recovery state is unreadable; refusing retry: {e}") from e
  if state.get("fingerprint") != fingerprint:
    state = {"fingerprint": fingerprint, "attempts": 0}
  attempts = int(state.get("attempts", 0))
  now = time.time()
  retry_after = float(state.get("retry_after", 0))
  if attempts >= KA2_MAX_ATTEMPTS:
    _log_ka2_throttled("KA2 Panda recovery exhausted its bounded attempts; remaining fail-closed")
    return None
  if now < retry_after:
    _log_ka2_throttled(f"KA2 Panda recovery backoff active for {retry_after - now:.0f}s")
    return None
  attempts += 1
  delay = KA2_BACKOFF_S[attempts - 1]
  # Reserve before touching hardware so a process restart cannot create a tight loop.
  _write_json(KA2_RECOVERY_STATE, {
    "fingerprint": fingerprint, "attempts": attempts,
    "retry_after": now + delay, "last_attempt": int(now),
  })
  return attempts, delay


def _log_ka2_throttled(message):
  global _last_ka2_log
  now = time.monotonic()
  if now - _last_ka2_log >= 60:
    cloudlog.warning(message)
    _last_ka2_log = now


def _probe_ka2(artifacts):
  try:
    serials = Panda.list(usb_only=True)
  except Exception as e:
    return {"kind": "unknown", "reason": f"USB enumeration failed: {e}"}

  for serial in serials:
    try:
      p = Panda(serial, cli=False)
    except Exception as e:
      return {"kind": "unknown", "reason": f"cannot open Panda {serial}: {e}"}
    try:
      if not p.is_connected_usb():
        return {"kind": "unknown", "serial": serial, "reason": "KA2 Panda did not connect over USB"}
      if not p.is_internal():
        continue
      version = p.get_version()
      if p.bootstub:
        if version != artifacts["bootstub_version"]:
          kind = "bootstub-mismatch"
        else:
          kind = "bootstub" if _bootstub_marker_matches(serial, artifacts) else "bootstub-unverified"
        return {"kind": kind, "serial": serial, "version": version}
      current = p.up_to_date(fn=artifacts["app_path"])
      if not current:
        return {"kind": "app-outdated", "serial": serial, "version": version}
      if version != artifacts["app_version"]:
        return {"kind": "unknown", "serial": serial, "version": version,
                "reason": "app signature matched but firmware version did not"}
      health = p.health()
      bad = (health.get("faults", 0) != 0 or health.get("fault_status", 0) != 0 or
             health.get("heartbeat_lost", False) or health.get("safety_rx_checks_invalid", False))
      if bad:
        return {"kind": "unhealthy", "serial": serial, "version": version, "health": health}
      if not _bootstub_marker_matches(serial, artifacts):
        return {"kind": "app-bootstub-unverified", "serial": serial, "version": version,
                "reason": "installed bootstub has no matching verified marker"}
      return {"kind": "ready", "serial": serial, "version": version, "health": health}
    except Exception as e:
      return {"kind": "unknown", "serial": serial, "reason": f"Panda query failed: {e}"}
    finally:
      p.close()

  try:
    if PandaDFU.usb_list():
      return {"kind": "rom-dfu"}
  except Exception as e:
    return {"kind": "unknown", "reason": f"DFU enumeration failed: {e}"}
  return {"kind": "no-device"}


def _run_ka2_gpio_helper(mode):
  helper = os.path.join(BASEDIR, "panda", "scripts", "reflash_internal_panda.py")
  command = ["sudo", "-n", sys.executable, helper, mode]
  result = subprocess.run(command, capture_output=True, text=True, timeout=25, check=False)
  cloudlog.info("KA2 GPIO helper %s exit=%d stdout=%s stderr=%s",
                mode, result.returncode, result.stdout.strip(), result.stderr.strip())
  if result.returncode != 0:
    raise RuntimeError(f"KA2 GPIO helper {mode} failed: {result.stderr.strip() or result.stdout.strip()}")


def _verify_rom_bootstub(artifacts):
  dfu_util = shutil.which("dfu-util")
  if dfu_util is None:
    raise RuntimeError("dfu-util is required to verify the bootstub before reset")
  readback_fd, readback_path = tempfile.mkstemp(prefix="ka2-panda-bootstub-", suffix=".bin")
  os.close(readback_fd)
  try:
    command = [
      "sudo", "-n", dfu_util, "-d", "0483:df11", "-a", "0",
      "-s", f"0x08000000:{artifacts['bootstub_size']}", "-U", readback_path,
    ]
    result = subprocess.run(command, capture_output=True, text=True, timeout=25, check=False)
    if result.returncode != 0:
      raise RuntimeError(f"ROM DFU bootstub readback failed: {result.stderr.strip()}")
    with open(readback_path, "rb") as f:
      readback_sha = hashlib.sha256(f.read()).hexdigest()
    if readback_sha != artifacts["bootstub_sha"]:
      raise RuntimeError(f"bootstub readback mismatch: {readback_sha}")
    cloudlog.info("KA2 LDO bootstub readback verified sha256=%s", readback_sha)
  finally:
    try:
      os.unlink(readback_path)
    except FileNotFoundError:
      pass


def _flash_app_from_usb(serial, artifacts, require_bootstub):
  with Panda(serial, cli=False) as p:
    if not p.is_connected_usb():
      raise RuntimeError("KA2 Panda app flash requires USB transport")
    if p.is_internal() is not True:
      raise RuntimeError("refusing to flash a non-internal Panda")
    if require_bootstub:
      if (not p.bootstub or p.get_version() != artifacts["bootstub_version"] or
          not _bootstub_marker_matches(serial, artifacts)):
        raise RuntimeError("Panda bootstub does not match the verified LDO bootstub")
    elif p.bootstub:
      if p.get_version() != artifacts["bootstub_version"]:
        raise RuntimeError("Panda bootstub version is incompatible")
    elif not _bootstub_marker_matches(serial, artifacts):
      raise RuntimeError("app update refused: installed bootstub has not been verified")
    if p.up_to_date(fn=artifacts["app_path"]):
      cloudlog.info("KA2 Panda already matches signed app; no flash needed")
      if p.bootstub:
        _run_ka2_gpio_helper("--boot0-low-only")
        p.reset(reconnect=True)
    else:
      cloudlog.warning("KA2 flashing signed app over USB serial=%s sha256=%s",
                       serial, artifacts["app_sha"])
      _run_ka2_gpio_helper("--boot0-low-only")
      p.flash(fn=artifacts["app_path"], reconnect=True)


def _wait_for_written_bootstub(artifacts, timeout):
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    state = _probe_ka2(artifacts)
    if (state["kind"] in ("bootstub", "bootstub-unverified") and
        state.get("version") == artifacts["bootstub_version"]):
      return state
    time.sleep(0.1)
  return None


def _full_rom_recovery(artifacts):
  if not PandaDFU.usb_list():
    _run_ka2_gpio_helper("--dfu-only")
  deadline = time.monotonic() + 10
  while not PandaDFU.usb_list() and time.monotonic() < deadline:
    time.sleep(0.1)
  if not PandaDFU.usb_list():
    raise RuntimeError("STM32 ROM DFU did not enumerate")
  # PandaDFU.recover() issues GO. Some ROM builds remain in DFU; others jump
  # directly to the newly written bootstub. Close DFU before any GPIO reset.
  with PandaDFU(None) as dfu:
    dfu.recover()
  readback_verified = False
  if PandaDFU.usb_list():
    _verify_rom_bootstub(artifacts)
    readback_verified = True
    _run_ka2_gpio_helper("--start-bootstub-only")
  elif _wait_for_written_bootstub(artifacts, timeout=3) is None:
    # GO can return without a USB device in the short ROM-to-bootstub window.
    # A single BOOT0-low NRST pulse starts the bootstub if it has not yet run.
    _run_ka2_gpio_helper("--start-bootstub-only")

  state = _wait_for_written_bootstub(artifacts, timeout=10)
  if state is None:
    raise RuntimeError("verified bootstub did not enumerate after ROM recovery")
  if readback_verified:
    cloudlog.info("KA2 ROM bootstub bytes verified by USB DFU readback")
  else:
    cloudlog.info("KA2 ROM GO entered expected bootstub; DFU readback was unavailable")
  if state["kind"] not in ("bootstub", "bootstub-unverified"):
    raise RuntimeError(f"unexpected state after bootstub reset: {state}")
  _save_bootstub_marker(state["serial"], artifacts)


def panda_ready() -> bool:
  """Is the panda up and running the firmware we ship? (legacy non-KA2 check)"""
  try:
    if not Panda.wait_for_panda(None, timeout=PANDA_WAIT_S):
      cloudlog.warning("no panda found")
      return False
    with Panda(cli=False) as p:
      if p.bootstub:
        cloudlog.warning(f"panda stuck in bootstub, version {p.get_version()}")
        return False
      if not p.up_to_date():
        cloudlog.warning(f"panda firmware out of date, version {p.get_version()}")
        return False
      return True
  except Exception:
    cloudlog.exception("pandad.panda_check_failed")
    return False


def flash_panda() -> None:
  """Reflash bootstub + app from the ST bootloader. Works from any state the panda can be in."""
  if KA2:
    raise RuntimeError("KA2 flashing is handled by ka2_wait_and_connect")
  cloudlog.warning("flashing panda")
  HARDWARE.recover_internal_panda()
  assert Panda.wait_for_dfu(None, timeout=5), "panda didn't enter DFU"
  with PandaDFU(None) as dfu:
    dfu.recover()
  assert Panda.wait_for_panda(None, timeout=5), "panda didn't boot into bootstub"
  with Panda(cli=False) as p:
    p.flash()
  cloudlog.warning("done flashing panda")


def ka2_wait_and_connect() -> bool:
  """Update/verify the internal KA2 Panda before allowing boardd to start."""
  try:
    artifacts = _firmware_artifacts()
  except Exception:
    _log_ka2_throttled("KA2 Panda firmware artifact validation failed")
    cloudlog.exception("KA2: refusing flash with invalid artifacts")
    return False

  state = _probe_ka2(artifacts)
  if state["kind"] == "ready":
    _clear_retry_state()
    return True
  if state["kind"] in ("unhealthy", "unknown"):
    _log_ka2_throttled(f"KA2 Panda is not safe to update/connect: {state}")
    return False

  fingerprint = _state_fingerprint(state, artifacts)
  try:
    reservation = _reserve_recovery_attempt(fingerprint)
  except Exception:
    cloudlog.exception("KA2: could not reserve bounded recovery attempt")
    return False
  if reservation is None:
    return False
  attempt, delay = reservation
  cloudlog.warning("KA2 Panda auto-update attempt %d/%d state=%s backoff=%ds app=%s bootstub=%s",
                   attempt, KA2_MAX_ATTEMPTS, state, delay,
                   artifacts["app_sha"], artifacts["bootstub_sha"])
  try:
    if state["kind"] == "bootstub":
      _flash_app_from_usb(state["serial"], artifacts, require_bootstub=True)
    elif state["kind"] == "app-outdated" and _bootstub_marker_matches(state["serial"], artifacts):
      _flash_app_from_usb(state["serial"], artifacts, require_bootstub=False)
    else:
      _full_rom_recovery(artifacts)
      state = _probe_ka2(artifacts)
      if state["kind"] != "bootstub":
        raise RuntimeError(f"bootstub missing after ROM recovery: {state}")
      _flash_app_from_usb(state["serial"], artifacts, require_bootstub=True)

    final = _probe_ka2(artifacts)
    if final["kind"] != "ready":
      raise RuntimeError(f"app failed version/signature/health verification: {final}")
    _save_bootstub_marker(final["serial"], artifacts)
    _clear_retry_state()
    cloudlog.info("KA2 Panda app verified before boardd: serial=%s version=%s health=%s",
                  final["serial"], final["version"], final["health"])
    return True
  except Exception:
    cloudlog.exception("KA2 Panda auto-update failed; keeping boardd stopped")
    return False


def main() -> None:
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  try:
    for s in Panda.list(usb_only=KA2):
      with Panda(s) as p:
        if KA2 and not p.is_connected_usb():
          continue
        health = p.health()
        if p.is_internal() and health["heartbeat_lost"]:
          Params().put_bool("PandaHeartbeatLost", True, block=True)
          cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      count += 1

      if KA2:
        if not ka2_wait_and_connect():
          time.sleep(5)
          continue
      else:
        HARDWARE.reset_internal_panda()
        if not panda_ready():
          flash_panda()
          assert panda_ready(), "panda not ready after flashing"

      os.environ['MANAGER_DAEMON'] = 'pandad'
      process = subprocess.Popen(["./pandad"], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
      process.wait()
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")
      time.sleep(3)


if __name__ == "__main__":
  main()
