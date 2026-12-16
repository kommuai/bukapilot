#!/usr/bin/env python3
import os
import time
import ctypes
import select
import threading

import openpilot.cereal.messaging as messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.hardware import KA2
from openpilot.common.utils import sudo_write
from openpilot.common.realtime import config_realtime_process, Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.common.gpio import gpiochip_get_ro_value_fd, gpioevent_data, get_irqs_for_action
from openpilot.system.sensord.sensors.i2c_sensor import Sensor

if KA2:
  from openpilot.system.sensord.sensors.icm42670_accel import ICM42670_Accel
  from openpilot.system.sensord.sensors.icm42670_gyro import ICM42670_Gyro
  from openpilot.system.sensord.sensors.icm42670_temp import ICM42670_Temp
  from openpilot.system.sensord.sensors.lis2mdl_magn import LIS2MDL_Magn
  I2C_BUS_IMU = 3
else:
  from openpilot.system.sensord.sensors.lsm6ds3_accel import LSM6DS3_Accel
  from openpilot.system.sensord.sensors.lsm6ds3_gyro import LSM6DS3_Gyro
  from openpilot.system.sensord.sensors.lsm6ds3_temp import LSM6DS3_Temp
  I2C_BUS_IMU = 1


def interrupt_loop(sensors: list[tuple[Sensor, str, bool]], event: threading.Event) -> None:
  pm = messaging.PubMaster([service for _, service, interrupt in sensors if interrupt])
  fd = gpiochip_get_ro_value_fd("sensord", 0, 84)
  for irq in get_irqs_for_action("sensord"):
    sudo_write('2\n', f"/proc/irq/{irq}/smp_affinity_list")

  offset = time.time_ns() - time.monotonic_ns()
  poller = select.poll()
  poller.register(fd, select.POLLIN | select.POLLPRI)
  while not event.is_set():
    events = poller.poll(100)
    if not events:
      cloudlog.error("poll timed out")
      continue
    if not (events[0][1] & (select.POLLIN | select.POLLPRI)):
      cloudlog.error("no poll events set")
      continue

    dat = os.read(fd, ctypes.sizeof(gpioevent_data) * 16)
    evd = gpioevent_data.from_buffer_copy(dat)
    cur_offset = time.time_ns() - time.monotonic_ns()
    if abs(cur_offset - offset) > 10 * 1e6:
      cloudlog.warning(f"time jumped: {cur_offset} {offset}")
      offset = cur_offset
      continue

    ts = evd.timestamp - cur_offset
    for sensor, service, interrupt in sensors:
      if not interrupt:
        continue
      try:
        evt = sensor.get_event(ts)
        if sensor.is_data_valid():
          msg = messaging.new_message(service, valid=True)
          setattr(msg, service, evt)
          pm.send(service, msg)
      except Sensor.DataNotReady:
        pass
      except Exception:
        cloudlog.exception(f"Error processing {service}")


def polling_loop(sensor: Sensor, service: str, event: threading.Event) -> None:
  pm = messaging.PubMaster([service])
  rk = Ratekeeper(SERVICE_LIST[service].frequency, print_delay_threshold=None)
  while not event.is_set():
    try:
      evt = sensor.get_event()
      if sensor.is_data_valid():
        msg = messaging.new_message(service, valid=True)
        setattr(msg, service, evt)
        pm.send(service, msg)
    except Exception:
      cloudlog.exception(f"Error in {service} polling loop")
    rk.keep_time()


def main() -> None:
  if KA2:
    config_realtime_process([1], 1)
    sensors_cfg = [
      (ICM42670_Accel(I2C_BUS_IMU), "accelerometer", False),
      (ICM42670_Gyro(I2C_BUS_IMU), "gyroscope", False),
      (ICM42670_Temp(I2C_BUS_IMU), "temperatureSensor", False),
      (LIS2MDL_Magn(I2C_BUS_IMU), "magnetometer", False),
    ]
  else:
    config_realtime_process([2], 10)
    sensors_cfg = [
      (LSM6DS3_Accel(I2C_BUS_IMU), "accelerometer", True),
      (LSM6DS3_Gyro(I2C_BUS_IMU), "gyroscope", True),
      (LSM6DS3_Temp(I2C_BUS_IMU), "temperatureSensor", False),
    ]

  for sensor, _, _ in sensors_cfg:
    try:
      sensor.reset()
    except Exception:
      cloudlog.exception(f"Error initializing {sensor} sensor")

  exit_event = threading.Event()
  threads: list[threading.Thread] = []
  if not KA2:
    threads.append(threading.Thread(target=interrupt_loop, args=(sensors_cfg, exit_event), daemon=True))
  for sensor, service, interrupt in sensors_cfg:
    try:
      sensor.init()
      if KA2 or not interrupt:
        threads.append(threading.Thread(target=polling_loop, args=(sensor, service, exit_event), daemon=True))
    except Exception:
      cloudlog.exception(f"Error initializing {service} sensor")

  try:
    for thread in threads:
      thread.start()
    while any(thread.is_alive() for thread in threads):
      time.sleep(1)
  except KeyboardInterrupt:
    pass
  finally:
    exit_event.set()
    for thread in threads:
      if thread.is_alive():
        thread.join()
    for sensor, _, _ in sensors_cfg:
      try:
        sensor.shutdown()
      except Exception:
        cloudlog.exception("Error shutting down sensor")


if __name__ == "__main__":
  main()
