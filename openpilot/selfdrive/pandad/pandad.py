#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import os
import signal
import subprocess
import time

from panda import Panda, PandaDFU
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog

KA2 = os.path.isfile("/KA2")
PANDA_WAIT_S = 10 if KA2 else 1


def panda_ready(*, check_fw: bool = True) -> bool:
  """Is the panda up and running the firmware we ship?"""
  try:
    if not Panda.wait_for_panda(None, timeout=PANDA_WAIT_S):
      cloudlog.warning("no panda found")
      return False
    with Panda(cli=False) as p:
      if check_fw and p.bootstub:
        cloudlog.warning(f"panda stuck in bootstub, version {p.get_version()}")
        return False
      if check_fw and not p.up_to_date():
        cloudlog.warning(f"panda firmware out of date, version {p.get_version()}")
        return False
      return True
  except Exception:
    cloudlog.exception("pandad.panda_check_failed")
    return False


def flash_panda_spi_only() -> None:
  """KA2 / Kedua: flash over SPI only. Caller must ensure bootstub is already safe."""
  cloudlog.warning("flashing panda (KA2 SPI-only)")
  assert Panda.wait_for_panda(None, timeout=15), "internal panda not on SPI"
  with Panda(cli=False) as p:
    if not p.bootstub:
      raise RuntimeError("KA2: refuse flash from app — use safe bootstub + --spi-only")
    p.flash(reconnect=False)
  cloudlog.warning("done flashing panda (KA2)")


def flash_panda() -> None:
  """Reflash bootstub + app from the ST bootloader. Works from any state the panda can be in."""
  if KA2:
    flash_panda_spi_only()
    return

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
  """Camera-style: wait for SPI panda; never SoC NRST; never auto-flash on ready failure."""
  if not Panda.wait_for_panda(None, timeout=10):
    cloudlog.info("KA2: no panda on SPI yet")
    return False

  if panda_ready(check_fw=True):
    return True

  try:
    with Panda(cli=False) as p:
      cloudlog.warning(
        "KA2: panda not ready (bootstub=%s ver=%s) — waiting without boardd or auto-flash",
        p.bootstub,
        p.get_version(),
      )
  except Exception:
    cloudlog.exception("KA2: panda present but health/version check failed")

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
    for s in Panda.list():
      with Panda(s) as p:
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