#!/usr/bin/env python3
"""KA2 Kedua: routine app update from bootstub without touching RK3588 GPIO."""
import os
import sys

PANDA_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PANDA_ROOT)

from panda import Panda

def main():
  print('KA2 SPI-only app flash (no SoC GPIO)')
  assert Panda.wait_for_panda(None, 10), 'panda not on SPI'
  p = Panda()
  if not p.bootstub:
    raise SystemExit('not in bootstub — use reflash_internal_panda.py for DFU recovery only')
  print('bootstub', p.get_version())
  p.flash()
  print('done')

if __name__ == '__main__':
  main()
