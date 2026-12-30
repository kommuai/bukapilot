#!/usr/bin/env python3
"""KA2: flash bootstub + app without RK3588 NRST/BOOT0 GPIO."""
import os
import sys
import time

PANDA_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PANDA_ROOT)

from panda import Panda, PandaDFU


def main():
    print("KA2 flash: ROM DFU for bootstub, then SPI app (no SoC GPIO)")
    assert Panda.wait_for_panda(None, 15), "panda not visible on SPI"
    p = Panda()
    print("start: bootstub=%s version=%s" % (p.bootstub, p.get_version()))

    print("enter STM32 ROM DFU via USB (no SoC NRST)")
    p.reset(enter_bootloader=True, reconnect=False)
    time.sleep(0.5)

    print("waiting for USB DFU 0483:df11...")
    assert Panda.wait_for_dfu(None, 15), "STM32 ROM DFU did not enumerate"
    print("flashing bootstub")
    PandaDFU(None).recover()

    print("waiting for bootstub on SPI...")
    assert Panda.wait_for_panda(None, 15), "panda not back on SPI after bootstub"
    p = Panda()
    assert p.bootstub, "expected bootstub after recover"
    print("bootstub version:", p.get_version())

    print("flashing app")
    p.flash()

    assert Panda.wait_for_panda(None, 15), "panda missing after app flash"
    p = Panda()
    print("done: bootstub=%s version=%s" % (p.bootstub, p.get_version()))
    if p.bootstub:
        raise SystemExit("still in bootstub after app flash")


if __name__ == "__main__":
    main()