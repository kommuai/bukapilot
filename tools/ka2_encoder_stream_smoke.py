#!/usr/bin/env python3
import time
from cereal import messaging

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