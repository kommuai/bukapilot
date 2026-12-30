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
RK3588_GPIO4_A7_IOMUX_OFFSET = 0x84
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


def read_gpio4_mux(offset, shift):
  fd = os.open("/dev/mem", os.O_RDONLY | os.O_SYNC)
  try:
    with mmap.mmap(fd, 4096, flags=mmap.MAP_SHARED, prot=mmap.PROT_READ,
                   offset=RK3588_IOMUX_PAGE) as mm:
      value = struct.unpack_from("<I", mm, offset)[0]
  finally:
    os.close(fd)
  return value, (value >> shift) & 0x0f


def set_gpio4_b2_mux(mux):
  fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
  try:
    with mmap.mmap(fd, 4096, flags=mmap.MAP_SHARED,
                   prot=mmap.PROT_READ | mmap.PROT_WRITE,
                   offset=RK3588_IOMUX_PAGE) as mm:
      # Rockchip hiword mask writes the GPIO4_B2 mux field [11:8].
      word = 0x0f000000 | ((mux & 0x0f) << 8)
      struct.pack_into("<I", mm, RK3588_GPIO4_B2_IOMUX_OFFSET, word)
      value = struct.unpack_from("<I", mm, RK3588_GPIO4_B2_IOMUX_OFFSET)[0]
  finally:
    os.close(fd)
  actual = (value >> 8) & 0x0f
  if actual != mux:
    raise RuntimeError(f"GPIO4_B2 IOMUX mismatch: expected {mux}, got {actual}")
  return actual


def set_nrst_gpio_mux():
  value = set_gpio4_b2_mux(0)
  print(f"GPIO4_B2 IOMUX set to GPIO (mux={value})")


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



def flash_app_spi_only():
  """Flash signed app over SPI while MCU is already in bootstub. No SoC GPIO."""
  from panda import Panda
  print("KA2 SPI-only: flashing app (bootstub must already be correct)")
  assert Panda.wait_for_panda(None, 10), "internal panda not visible on SPI"
  p = Panda()
  if not p.bootstub:
    raise RuntimeError(
      "MCU is not in bootstub — use full DFU reflash only for recovery "
      "(expect RK3588 reboot); normal updates use --spi-only from bootstub."
    )
  print(f"bootstub OK, git {p.get_version()}")
  p.flash()
  print("SPI app flash done; MCU will reset into app")


def ensure_root():
  if os.geteuid() == 0:
    return
  sudo = shutil.which("sudo")
  if sudo is None:
    raise RuntimeError("Root access is required; run this script with sudo")
  print("Re-running with sudo for GPIO and IOMUX access")
  os.execv(sudo, [sudo, "-n", sys.executable, os.path.abspath(__file__), *sys.argv[1:]])


def main():
  parser = argparse.ArgumentParser(description="Control the internal Panda through STM32 ROM DFU.")
  parser.add_argument("--dfu-only", action="store_true",
                      help="enter STM32 ROM DFU and verify enumeration without flashing")
  parser.add_argument("--start-bootstub-only", action="store_true",
                      help="hold BOOT0 low and pulse NRST once to start the verified bootstub")
  parser.add_argument("--boot0-low-only", action="store_true",
                      help="hold BOOT0 low without resetting the Panda")
  parser.add_argument("--spi-only", action="store_true",
                      help="legacy manual app flash over SPI; not used by KA2 pandad")
  args = parser.parse_args()

  modes = sum((args.dfu_only, args.start_bootstub_only, args.boot0_low_only, args.spi_only))
  if modes > 1:
    raise RuntimeError("reset/flash modes are mutually exclusive")
  if args.spi_only:
    flash_app_spi_only()
    return

  ensure_root()
  if not args.dfu_only and not args.start_bootstub_only and not args.boot0_low_only:
    from panda import Panda, PandaDFU

  # BOOT0 is GPIO4_A7, already muxed to GPIO on KA2. Refuse to write another
  # mux field speculatively if this board does not match the verified wiring.
  _, boot0_mux = read_gpio4_mux(RK3588_GPIO4_A7_IOMUX_OFFSET, 12)
  if boot0_mux != 0:
    raise RuntimeError(f"GPIO4_A7/BOOT0 is not muxed to GPIO (mux={boot0_mux})")
  if args.boot0_low_only:
    gpio_init(STM32_BOOT0_GPIO, initial_high=False)
    gpio_set(STM32_BOOT0_GPIO, False)
    print(f"BOOT0 GPIO {STM32_BOOT0_GPIO} held low", flush=True)
    return
  boot0_snapshot = gpio_snapshot(STM32_BOOT0_GPIO)
  nrst_snapshot = gpio_snapshot(STM32_NRST_GPIO)
  canfd_was_bound = canfd_is_bound()
  _, b2_mux = read_gpio4_mux(RK3588_GPIO4_B2_IOMUX_OFFSET, 8)

  try:
    # GPIO4_B2 is also CAN1 RX on KA2; release CAN before using it for NRST.
    set_canfd_bound(False)
    set_nrst_gpio_mux()
    gpio_init(STM32_NRST_GPIO, initial_high=True)
    boot0_high = not args.start_bootstub_only
    gpio_init(STM32_BOOT0_GPIO, initial_high=boot0_high)
    gpio_set(STM32_BOOT0_GPIO, boot0_high)
    print(f"BOOT0 GPIO {STM32_BOOT0_GPIO} {'high' if boot0_high else 'low'}; pulsing NRST GPIO {STM32_NRST_GPIO}",
          flush=True)
    time.sleep(0.5)
    gpio_set(STM32_NRST_GPIO, False)
    time.sleep(0.5)
    gpio_set(STM32_NRST_GPIO, True)

    if args.start_bootstub_only:
      print("BOOT0-low NRST pulse completed once; bootstub may now start", flush=True)
      return

    dfu_device = wait_for_dfu(10)
    if not dfu_device:
      raise RuntimeError("STM32 ROM USB DFU did not enumerate (0483:df11)")
    print(f"STM32 ROM USB DFU enumerated: {dfu_device}", flush=True)
    if args.dfu_only:
      print("DFU-only requested; leaving firmware unchanged", flush=True)
      return

    with PandaDFU(None) as dfu:
      dfu.recover()
    if not wait_for_dfu(5):
      raise RuntimeError("ROM DFU disappeared after PandaDFU.recover")
    # GO does not leave ROM DFU on this KA2. Boot0 was sampled by ROM; restart
    # once with BOOT0 low so the newly written bootstub executes.
    gpio_set(STM32_BOOT0_GPIO, False)
    time.sleep(0.1)
    gpio_set(STM32_NRST_GPIO, False)
    time.sleep(0.5)
    gpio_set(STM32_NRST_GPIO, True)
    if not Panda.wait_for_panda(None, 10):
      raise RuntimeError("Panda bootstub did not enumerate after NRST")
    with Panda(cli=False) as p:
      if not p.bootstub:
        raise RuntimeError("Panda did not enter bootstub after NRST")
      p.flash()
  finally:
    try:
      gpio_restore(STM32_BOOT0_GPIO, boot0_snapshot)
    finally:
      try:
        gpio_restore(STM32_NRST_GPIO, nrst_snapshot)
      finally:
        try:
          set_gpio4_b2_mux(b2_mux)
        finally:
          set_canfd_bound(canfd_was_bound)


if __name__ == "__main__":
  main()
