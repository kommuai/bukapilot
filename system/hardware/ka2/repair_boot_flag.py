#!/usr/bin/env python3
"""Repair a KA2 GPT boot flag left behind by an earlier slot switch."""

import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys

DISK = "/dev/mmcblk0"
BOOT_FLAG = "LegacyBIOSBootable"
SLOTS = {"_a": (1, 3, 10), "_b": (9, 8, 11)}


def command(*args: str) -> str:
  return subprocess.check_output(args, text=True).strip()


def partition_table() -> dict[str, dict]:
  table = json.loads(command("sudo", "-n", "sfdisk", "--lock=no", "--json", DISK))["partitiontable"]
  if table["label"] != "gpt" or table["device"] != DISK:
    raise RuntimeError("expected the KA2 GPT on " + DISK)
  return {partition["node"]: partition for partition in table["partitions"]}


def device_number(path: str) -> str:
  number = Path(path).stat().st_rdev
  return f"{os.major(number)}:{os.minor(number)}"


def repair_boot_flag() -> None:
  # Serialize against another copy so each read, write and readback sees one repair.
  with open(DISK, "rb", buffering=0) as disk:
    fcntl.flock(disk, fcntl.LOCK_EX)
    slot = command("/boot/abctl").splitlines()[0].removeprefix("current_slot=")
    if slot not in SLOTS:
      raise RuntimeError(f"unexpected abctl slot {slot!r}")
    inactive = "_b" if slot == "_a" else "_a"
    active_uboot, active_boot, active_root = SLOTS[slot]
    inactive_uboot, inactive_boot, inactive_root = SLOTS[inactive]
    expected_labels = {
      active_uboot: "uboot", active_boot: "boot", active_root: "rootfs",
      inactive_uboot: "uboot_b", inactive_boot: "boot_b", inactive_root: "rootfs_b",
    }

    table = partition_table()
    for number, name in expected_labels.items():
      if table.get(f"{DISK}p{number}", {}).get("name") != name:
        raise RuntimeError(f"p{number} does not have the expected label {name}")

    for mount, number in (("/root-ro", active_root), ("/boot", active_boot)):
      mounted = command("findmnt", "--noheadings", "--output", "MAJ:MIN", "--mountpoint", mount)
      if mounted != device_number(f"{DISK}p{number}"):
        raise RuntimeError(f"{mount} is not mounted from p{number}")

    expected_attrs = {}
    for number, bootable in ((active_boot, True), (inactive_boot, False)):
      attrs = set(table[f"{DISK}p{number}"].get("attrs", "").replace(",", " ").split())
      desired = attrs - {BOOT_FLAG}
      if bootable:
        desired.add(BOOT_FLAG)
      expected_attrs[number] = desired
      if desired != attrs:
        # The mounted partitions keep their current kernel mappings.
        command("sudo", "-n", "sfdisk", "--lock=no", "--no-reread", "--no-tell-kernel",
                "--part-attrs", DISK, str(number), ",".join(sorted(desired)))

    readback = partition_table()
    for number, desired in expected_attrs.items():
      attrs = set(readback[f"{DISK}p{number}"].get("attrs", "").replace(",", " ").split())
      if attrs != desired:
        raise RuntimeError(f"GPT attribute readback failed on p{number}")
    if readback != table:
      print(f"KA2 boot flag repaired for slot {slot}. It takes effect on the next reboot.")


if __name__ == "__main__":
  try:
    repair_boot_flag()
  except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError, KeyError, IndexError) as e:
    print(f"KA2 boot flag repair failed: {e}", file=sys.stderr)
    sys.exit(1)
