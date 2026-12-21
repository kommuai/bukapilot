#!/usr/bin/env python3
import argparse
import mmap
import os
import struct
import subprocess
import shutil
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

STM32_BOOT0_GPIO = 135
STM32_NRST_GPIO = 138
CANFD_DEVICE = "fea60000.can"
CANFD_DRIVER = "/sys/bus/platform/drivers/rockchip_canfd"
GPIO_ROOT = "/sys/class/gpio"
RK3588_IOMUX_PAGE = 0xfd5f8000
RK3588_GPIO4_B2_IOMUX_OFFSET = 0x88


def gpio_path(pin):
  return os.path.join(GPIO_ROOT, f"gpio{pin}")


def gpio_snapshot(pin):
  path = gpio_path(pin)
  if not os.path.isdir(path):
    return None
  with open(os.path.join(path, "direction")) as f:
    direction = f.read().strip()
  value = None
  if direction == "out":
    with open(os.path.join(path, "value")) as f:
      value = f.read().strip()
  return direction, value


def gpio_init(pin, initial_high):
  path = gpio_path(pin)
  if not os.path.isdir(path):
    with open(os.path.join(GPIO_ROOT, "export"), "w") as f:
      f.write(str(pin))
    for _ in range(100):
      if os.path.isdir(path):
        break
      time.sleep(0.01)
  if not os.path.isdir(path):
    raise RuntimeError(f"GPIO {pin} did not export")

  # Writing "high"/"low" selects output and its initial value together.
  with open(os.path.join(path, "direction"), "w") as f:
    f.write("high" if initial_high else "low")


def gpio_set(pin, high):
  with open(os.path.join(gpio_path(pin), "value"), "w") as f:
    f.write("1" if high else "0")


def gpio_restore(pin, snapshot):
  path = gpio_path(pin)
  if snapshot is None:
    if os.path.isdir(path):
      with open(os.path.join(GPIO_ROOT, "unexport"), "w") as f:
        f.write(str(pin))
    return

  direction, value = snapshot
  if direction == "out":
    gpio_set(pin, value == "1")
  else:
    with open(os.path.join(path, "direction"), "w") as f:
      f.write(direction)


def set_nrst_gpio_mux():
  fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
  try:
    with mmap.mmap(fd, 4096, flags=mmap.MAP_SHARED,
                   prot=mmap.PROT_READ | mmap.PROT_WRITE,
                   offset=RK3588_IOMUX_PAGE) as mm:
      # Rockchip hiword mask: clear GPIO4_B2 mux bits [11:8] to select GPIO.
      struct.pack_into("<I", mm, RK3588_GPIO4_B2_IOMUX_OFFSET, 0x0f000000)
      value = struct.unpack_from("<I", mm, RK3588_GPIO4_B2_IOMUX_OFFSET)[0]
  finally:
    os.close(fd)

  if value & 0x0f00:
    raise RuntimeError(f"GPIO4_B2 IOMUX did not select GPIO: {value:#010x}")
  print(f"GPIO4_B2 IOMUX set to GPIO ({value:#010x})")


def canfd_is_bound():
  return os.path.islink(f"/sys/bus/platform/devices/{CANFD_DEVICE}/driver")


def set_canfd_bound(bound):
  device_bound = canfd_is_bound()
  if bound == device_bound:
    return
  action = "bind" if bound else "unbind"
  with open(os.path.join(CANFD_DRIVER, action), "w") as f:
    f.write(CANFD_DEVICE)


def wait_for_dfu(timeout):
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    result = subprocess.run(["lsusb", "-d", "0483:df11"], capture_output=True,
                            text=True, check=False)
    if "0483:df11" in result.stdout:
      return result.stdout.strip()
    time.sleep(0.1)
  return None


def ensure_root():
  if os.geteuid() == 0:
    return
  sudo = shutil.which("sudo")
  if sudo is None:
    raise RuntimeError("Root access is required; run this script with sudo")
  print("Re-running with sudo for GPIO and IOMUX access")
  os.execv(sudo, [sudo, sys.executable, os.path.abspath(__file__), *sys.argv[1:]])


def main():
  parser = argparse.ArgumentParser(description="Reflash the internal Panda via STM32 ROM DFU.")
  parser.add_argument("--dfu-only", action="store_true",
                      help="enter STM32 ROM DFU and verify enumeration without flashing")
  args = parser.parse_args()
  ensure_root()

  if not args.dfu_only:
    from panda import Panda, PandaDFU

  boot0_snapshot = gpio_snapshot(STM32_BOOT0_GPIO)
  nrst_snapshot = gpio_snapshot(STM32_NRST_GPIO)
  canfd_was_bound = canfd_is_bound()

  try:
    # GPIO4_B2 is also CAN1 RX on KA2; release the CAN pinmux so it can drive NRST.
    set_canfd_bound(False)
    set_nrst_gpio_mux()

    gpio_init(STM32_NRST_GPIO, initial_high=True)
    gpio_init(STM32_BOOT0_GPIO, initial_high=False)

    print(f"BOOT0 GPIO {STM32_BOOT0_GPIO} high; pulsing NRST GPIO {STM32_NRST_GPIO}")
    gpio_set(STM32_BOOT0_GPIO, True)
    time.sleep(0.5)
    gpio_set(STM32_NRST_GPIO, False)
    time.sleep(0.5)
    gpio_set(STM32_NRST_GPIO, True)

    dfu_device = wait_for_dfu(10)
    if not dfu_device:
      raise RuntimeError("STM32 ROM USB DFU did not enumerate (0483:df11)")
    print(f"STM32 ROM USB DFU enumerated: {dfu_device}")

    if args.dfu_only:
      print("DFU-only requested; leaving firmware unchanged")
      return

    # BOOT0 has already been sampled by the ROM; lower it for the post-flash boot.
    gpio_set(STM32_BOOT0_GPIO, False)

    print("flashing bootstub")
    PandaDFU(None).recover()

    print("flashing app")
    assert Panda.wait_for_panda(None, 10)
    p = Panda()
    assert p.bootstub
    p.flash()
  finally:
    try:
      gpio_restore(STM32_BOOT0_GPIO, boot0_snapshot)
    finally:
      try:
        gpio_restore(STM32_NRST_GPIO, nrst_snapshot)
      finally:
        set_canfd_bound(canfd_was_bound)


if __name__ == "__main__":
  main()
