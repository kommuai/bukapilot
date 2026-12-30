#!/usr/bin/env python3
"""KA2 Kedua: flash signed app over SPI only while already in bootstub.

Never calls enter_bootstub (0xd1) from app — that MCU reset can latch VCC4V0_CORE off.
Never touches SoC GPIO NRST. For bootstub recovery use ROM DFU once, then use this script.
"""
import os
import sys

from panda import Panda

FW = "/data/openpilot/panda/board/obj/panda_h7.bin.signed"


def main() -> int:
  if not os.path.isfile("/KA2"):
    print("Refusing: not a KA2 device", file=sys.stderr)
    return 2
  if not os.path.isfile(FW):
    print(f"Missing firmware: {FW}", file=sys.stderr)
    return 2

  if not Panda.wait_for_panda(None, timeout=15):
    print("No panda on SPI — restore a KA2-safe bootstub first (DFU), not an empty sector 0", file=sys.stderr)
    return 1

  with Panda(cli=False) as p:
    if not p.bootstub:
      print(
        "Refusing: panda is in APP mode. Do not reset into bootstub from here.",
        file=sys.stderr,
      )
      return 1
    print("bootstub version:", p.get_version())
    print("flashing", FW)
    p.flash(fn=FW, reconnect=False)

  print("Done (no reconnect). Power-cycle STM32 only if you must boot app; prefer leaving in bootstub until verified.")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())