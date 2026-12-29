#!/usr/bin/env python3
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from openpilot.cereal import messaging

MSGS = [
    "livestreamNarrowRoadEncodeData",
    "livestreamWideRoadEncodeData",
    "livestreamCabinEncodeData",
]
sm = messaging.SubMaster(MSGS)
t0 = time.time()
ok = {m: 0 for m in MSGS}
while time.time() - t0 < 8:
    sm.update(100)
    for m in MSGS:
        if sm.updated.get(m) and sm.valid.get(m):
            ok[m] += 1
print("packets", ok)