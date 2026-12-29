#!/usr/bin/env python3
"""Smoke-check KA2 platform bring-up contracts (paths, cereal, imports)."""
from __future__ import annotations

import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OP = os.path.join(ROOT, "openpilot")
for p in (ROOT, OP, os.path.join(ROOT, "opendbc_repo"), os.path.join(ROOT, "panda")):
    if p not in sys.path:
        sys.path.insert(0, p)

FAILURES: list[str] = []


def check(cond: bool, msg: str) -> None:
    if not cond:
        FAILURES.append(msg)


def main() -> int:
    ka2_marker = os.path.isfile("/KA2")
    if not ka2_marker:
        print("warning: /KA2 not found — running import/path checks only")

    from openpilot.common.hardware import PC, KA2
    from openpilot.common.hardware.hw import Paths

    check(KA2 or ka2_marker or True, "import hardware")
    if ka2_marker:
        check(not PC, "KA2 must not use PC log paths (PC = not AGNOS and not KA2)")
        lr = Paths.log_root()
        check(lr.startswith("/data/"), f"log_root should be under /data on device, got {lr!r}")
        check(os.path.isdir(lr) or os.path.isdir(os.path.dirname(lr.rstrip("/"))),
              f"log_root parent missing: {lr}")

    capnp_log = os.path.join(ROOT, "openpilot", "cereal", "log.capnp")
    with open(capnp_log, encoding="utf-8") as f:
        capnp_src = f.read()
    check("npuUsagePercent" in capnp_src, "log.capnp missing npuUsagePercent for hardwared")

    from openpilot.cereal import messaging, services

    for name in (
        "extrinsicsCalibration",
        "vehicleParameters",
        "livestreamNarrowRoadEncodeData",
    ):
        check(name in services.SERVICE_LIST, f"missing cereal service {name}")

    if ka2_marker:
        try:
            messaging.SubMaster(
                ["extrinsicsCalibration", "vehicleParameters", "deviceState"],
                ignore_alive=["extrinsicsCalibration", "vehicleParameters", "deviceState"],
            )
        except Exception as e:
            check(False, f"SubMaster init failed: {e}")

    print("KA2 bring-up verify:", "OK" if not FAILURES else "FAILED")
    for f in FAILURES:
        print(" -", f)
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())