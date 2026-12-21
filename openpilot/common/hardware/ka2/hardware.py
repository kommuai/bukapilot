import hashlib
import json
import os
import subprocess
import threading
import time
from pathlib import Path
import shutil
import re
import xml.etree.ElementTree as ET

from openpilot.cereal import log
from openpilot.common.gpio import get_irqs_for_action
from openpilot.common.hardware.base import HardwareBase, ThermalConfig, ThermalZone
from openpilot.common.hardware.ka2 import iwlist

# Use nmcli/mmcli subprocesses instead of python-dbus to avoid
# "malloc unaligned fastbin chunk detected" thread-unsafe C-library D-Bus errors.

SD_CARD_DEVICE = "/dev/mmcblk1"
NetworkType = log.DeviceState.NetworkType
NetworkStrength = log.DeviceState.NetworkStrength


def sudo_write(val, path) -> None:
  data = str(val)
  try:
    with open(path, "w") as f:
      f.write(data)
  except PermissionError:
    if subprocess.run(["sudo", "chmod", "a+w", path], check=False).returncode == 0:
      try:
        with open(path, "w") as f:
          f.write(data)
      except PermissionError:
        subprocess.run(["sudo", "sh", "-c", f"echo {data} > {path}"], check=False)
  except Exception:
    pass


def sudo_read(path: str) -> str:
  try:
    return subprocess.run(["sudo", "cat", path], check=True, capture_output=True, text=True).stdout.strip()
  except Exception:
    return ""


def affine_irq(val, action) -> None:
  if not (irqs := get_irqs_for_action(action)):
    print(f"No IRQs found for '{action}'")
    return
  for i in irqs:
    sudo_write(str(val), f"/proc/irq/{i}/smp_affinity_list")


class HardwareKa2(HardwareBase):
  _MODEM_CACHE_TTL = 1.0

  def __init__(self):
    super().__init__()
    self._lock = threading.RLock()
    self._sd_lock = threading.Lock()
    self._modem_cache: dict = {}
    self._modem_cache_ts: float = 0
    self._last_cellular_summary: str = "Unknown"
    self._last_usage_sample: tuple[float, int, int] | None = None
    self._sd_formatting = False

  def _sd_inserted(self) -> bool:
    try:
      out = subprocess.run(["lsblk", "-d", "-n", "-o", "NAME"], capture_output=True, text=True).stdout.strip()
      return SD_CARD_DEVICE.rsplit("/", 1)[-1] in out.splitlines()
    except Exception:
      return False

  def sd_status(self) -> str | None:
    nf = "SD card not formatted"
    try:
      with self._sd_lock:
        if self._sd_formatting:
          return "Formatting SD card"
      if not self._sd_inserted():
        return "SD card not inserted"
      if subprocess.run(["pgrep", "-x", "mkfs.ext4"], check=False).returncode == 0:
        return "Formatting SD card"
      if not (out := subprocess.run(["lsblk", "-n", "-r", "-o", "NAME,TYPE", SD_CARD_DEVICE],
                                    capture_output=True, text=True).stdout.splitlines()):
        return nf
      parts = [line.split()[0] for line in out if "part" in line]
      if len(parts) != 1 or subprocess.run(["blkid", "-o", "value", "-s", "TYPE", f"/dev/{parts[0]}"],
                                           capture_output=True, text=True).stdout.strip() != "ext4":
        return nf
      return None
    except Exception:
      return nf

  def is_sd_formatting(self) -> bool:
    with self._sd_lock:
      return self._sd_formatting

  def format_sd(self) -> bool:
    from openpilot.common.swaglog import cloudlog
    try:
      with self._sd_lock:
        if self._sd_formatting:
          return False
      if (st := self.sd_status()) is not None and ("not inserted" in st.lower() or "formatting" in st.lower()):
        return False
      with self._sd_lock:
        if self._sd_formatting:
          return False
        self._sd_formatting = True

      def worker():
        try:
          # Keep video scanning/remounting blocked until the new filesystem is ready.
          subprocess.run(f"sudo umount {SD_CARD_DEVICE}p*; sudo wipefs -a {SD_CARD_DEVICE}", shell=True, check=True)
          subprocess.run(["sudo", "sfdisk", SD_CARD_DEVICE], input="label: dos\n,;\n", text=True, check=True)
          subprocess.run(["sudo", "partprobe", SD_CARD_DEVICE], check=True)
          subprocess.run(["sudo", "udevadm", "trigger"], check=True)
          subprocess.run(f"echo y | sudo mkfs.ext4 {SD_CARD_DEVICE}p1", shell=True, check=True)
          r = subprocess.run(["sudo", "mount", "-a"], capture_output=True, text=True)
          mp = subprocess.run(["findmnt", "-n", "-o", "TARGET", f"{SD_CARD_DEVICE}p1"], capture_output=True, text=True).stdout.strip()
          if r.returncode == 0 and mp:
            subprocess.run(["sudo", "chown", f"{os.getuid()}:{os.getgid()}", mp], check=False)
            try:
              from openpilot.common.hardware.hw import Paths
              os.makedirs(Paths.log_root(), exist_ok=True)
            except OSError as e:
              cloudlog.warning(f"realdata mkdir after format: {e}")
          cloudlog.info("SD card formatted and mounted successfully." if r.returncode == 0 else f"Mount failed: {r.stderr.strip()}")
        except Exception as e:
          cloudlog.warning(f"SD format error: {e}")
        finally:
          with self._sd_lock:
            self._sd_formatting = False

      threading.Thread(target=worker, daemon=True).start()
      return True
    except Exception as e:
      cloudlog.warning(f"SD format error: {e}")
    return False

  def _run_nmcli(self, args, timeout=5) -> str:
    try:
      return subprocess.run(["nmcli"] + args, capture_output=True, text=True, timeout=timeout).stdout.strip()
    except Exception:
      return ""

  def _run_mmcli_json(self, args, timeout=5) -> dict:
    try:
      return json.loads(subprocess.run(["mmcli", "-J"] + args, capture_output=True, text=True, timeout=timeout).stdout)
    except Exception:
      return {}

  def _modem_json(self) -> dict:
    """Cached mmcli -J -m 0 result (1s TTL) to avoid repeated subprocess spawns."""
    import time
    now = time.monotonic()
    if now - self._modem_cache_ts < self._MODEM_CACHE_TTL and self._modem_cache:
      return self._modem_cache
    self._modem_cache = self._run_mmcli_json(["-m", "0"])
    self._modem_cache_ts = now
    return self._modem_cache

  def _modem_generic(self) -> dict:
    return self._modem_json().get("modem", {}).get("generic", {})

  def _modem_3gpp(self) -> dict:
    return self._modem_json().get("modem", {}).get("3gpp", {}) or {}

  def _wwan0_has_ipv4(self) -> bool:
    """True if wwan0 has a non-loopback IPv4 (data path up even if MM state lags)."""
    if not Path("/sys/class/net/wwan0").exists():
      return False
    try:
      out = subprocess.run(
        ["ip", "-4", "-o", "addr", "show", "dev", "wwan0"],
        capture_output=True, text=True, timeout=2,
      ).stdout
    except Exception:
      return False
    if " inet " not in out:
      return False
    addr = out.split(" inet ", 1)[1].split()[0].split("/")[0]
    return bool(addr) and not addr.startswith("127.")

  def _modem_network_type(self):
    """Return cellular NetworkType from ModemManager state, or None."""
    mg = self._modem_generic()
    if mg.get("state", "").lower() != "connected":
      return None
    at = mg.get("access-technologies", [])
    techs = " ".join(at).lower() if isinstance(at, list) else str(at).lower()
    if "lte" in techs:
      return NetworkType.cell4G
    if any(x in techs for x in ("umts", "hspa")):
      return NetworkType.cell3G
    return NetworkType.cell2G

  def _extract_kv(self, text: str, key: str) -> str:
    return next((line.split(":",1)[1].strip() for line in text.splitlines() if line.startswith(key)), "")

  def _sim_not_inserted(self, mg=None) -> bool:
    if mg is None:
      with self._lock:
        mg = self._modem_generic()
    return bool(mg) and ((not (sim := mg.get("sim")) or sim == "/") or (mg.get("state-failed-reason") or "").lower() == "sim-missing")

  def _get_bearer_info(self, mid: str) -> tuple[str, str, str, str, str] | None:
    # EC25 QMI newest bearer with ipv4 addr prefix gateway DNS
    bearer_re = re.compile(r"/org/freedesktop/ModemManager1/Bearer/\d+")
    for _ in range(30):
      if not (out := subprocess.run(["mmcli", "-m", mid], capture_output=True, text=True).stdout):
        time.sleep(1)
        continue
      if not (paths := sorted(set(bearer_re.findall(out)), key=lambda p: int(p.rsplit("/", 1)[-1]), reverse=True)):
        time.sleep(1)
        continue
      for bpath in paths:
        if not (bkv := subprocess.run(["mmcli", "-b", bpath, "--output-keyvalue"], capture_output=True, text=True).stdout):
          continue
        if not (addr := self._extract_kv(bkv, "bearer.ipv4-config.address")):
          continue
        if not (prefix := self._extract_kv(bkv, "bearer.ipv4-config.prefix")) or not prefix.isdigit():
          continue
        if not (gw := self._extract_kv(bkv, "bearer.ipv4-config.gateway")):
          continue
        return addr, prefix, gw, self._extract_kv(bkv, "bearer.ipv4-config.dns.value[1]"), self._extract_kv(bkv, "bearer.ipv4-config.dns.value[2]")
      time.sleep(1)
    return None

  def lookup_apn(self) -> str:
    with self._lock:
      if not (code := str((self.get_sim_info() or {}).get("mcc_mnc", "")).strip()):
        return ""
      mcc, mnc = code[:3], code[3:]
      try:
        root = ET.parse("/usr/share/mobile-broadband-provider-info/serviceproviders.xml").getroot()
        for p in root.iter("provider"):
          if any(n.get("mcc") == mcc and n.get("mnc") == mnc for n in p.iter("network-id")):
            return next((a.get("value") for a in p.iter("apn")
                         if any(u.get("type") == "internet" for u in a.iter("usage"))), "")
      except Exception:
        return ""
      return ""

  def find_modem_id(self) -> str:
    with self._lock:
      for _ in range(30):
        if (out := subprocess.run(["mmcli", "-L"], capture_output=True, text=True).stdout):
          if (m := re.search(r'/Modem/(\d+)', out)):
            return m.group(1)
        time.sleep(1)
      print("ERROR: no modem found after 30s")
      return ""

  # -- trivial overrides --

  def get_os_version(self):
    with open("/VERSION") as f:
      return f.read().strip()

  def get_device_type(self):
    return "ka2"

  def reboot(self, reason=None):
    subprocess.run(["sudo", "reboot"], check=False)

  def uninstall(self):
    Path("/data/__system_reset__").touch()
    os.sync()
    self.reboot()

  def get_current_power_draw(self):
    return HardwareBase.read_param_file("/sys/bus/i2c/devices/0-0040/hwmon/hwmon1/power1_input", int, 0) / 1e6

  def get_serial(self):
    try:
      if out := subprocess.run(["grep", "Serial", "/proc/cpuinfo"], capture_output=True, text=True).stdout:
        return out.split(':')[-1].strip()
    except Exception:
      pass
    return ""

  # -- network --

  def get_network_type(self):
    with self._lock:
      out = self._run_nmcli(["-t", "-f", "TYPE,STATE,NAME", "connection", "show", "--active"])
      if out:
        has_ethernet = False
        has_wifi = False
        has_gsm = False
        for line in out.splitlines():
          parts = line.split(':')
          conn_type = parts[0]
          conn_name = parts[2] if len(parts) > 2 else ""
          if "ethernet" in conn_type:
            has_ethernet = True
          elif "wireless" in conn_type and conn_name != "Hotspot":
            has_wifi = True
          elif conn_type == "gsm":
            has_gsm = True

        if has_ethernet:
          return NetworkType.ethernet
        if has_wifi:
          return NetworkType.wifi
        if has_gsm:
          if nt := self._modem_network_type():
            return nt

      # NM has no usable active connection -- check ModemManager directly
      # (wwan0 brought up via MM + ip, not managed by NM)
      if nt := self._modem_network_type():
        return nt
      return NetworkType.none

  def get_sim_info(self):
    with self._lock:
      modem_generic = self._modem_generic()
      if not (sim_path := modem_generic.get("sim")) or sim_path == "/":
        return {
          'sim_id': '',
          'mcc_mnc': None,
          'network_type': ["Unknown"],
          'sim_state': ["ABSENT"],
          'data_connected': False
        }

      sim_props = self._run_mmcli_json(["-i", sim_path.split('/')[-1]]).get("sim", {}).get("properties", {})
      state_ok = modem_generic.get("state", "").lower() == "connected"
      packet_attached = str(self._modem_3gpp().get("packet-service-state", "")).lower() == "attached"
      return {
        'sim_id': str(sim_props.get("iccid", "")),
        'mcc_mnc': str(sim_props.get("operator-code", "")),
        'network_type': ["Unknown"],
        'sim_state': ["READY"],
        'data_connected': state_ok or packet_attached or self._wwan0_has_ipv4(),
      }

  def get_imei(self, slot: int | None = None) -> str:
    # The upstream HardwareBase API has no slot argument; keep accepting it
    # for callers in this branch that still use the legacy multi-slot API.
    if slot not in (None, 0):
      return ""
    with self._lock:
      if imei := self._modem_generic().get("equipment-identifier"):
        return str(imei)
    mac = subprocess.run(["cat", "/sys/class/net/wlan0/address"], capture_output=True, text=True).stdout.strip()
    return hashlib.sha256(mac.replace(":", "").replace("-", "").encode()).hexdigest()[:15]

  def get_network_info(self):
    with self._lock:
      try:
        raw = subprocess.run(["mmcli", "-m", "0", "--command=AT+QNWINFO"],
                             capture_output=True, text=True, timeout=2).stdout
        if raw and "response: '" in raw:
          m = raw.split("response: '")[1].split("'")[0]
          if m.startswith('+QNWINFO: '):
            info_list = m.replace('+QNWINFO: ', '').replace('"', '').split(',')
            if len(info_list) == 4:
              ex_raw = subprocess.run(["mmcli", "-m", "0", '--command=AT+QENG="servingcell"'],
                                      capture_output=True, text=True, timeout=2).stdout
              ex = ex_raw.split("response: '")[1].split("'")[0] if "response: '" in ex_raw else ""
              return {
                'technology': info_list[0], 'operator': info_list[1],
                'band': info_list[2], 'channel': int(info_list[3]),
                'extra': ex.replace('+QENG: "servingcell",', '').replace('"', ''),
                'state': self._modem_generic().get("state", "unknown").upper(),
              }
      except Exception:
        pass
    return None

  def parse_strength(self, percentage):
    if percentage < 25:
      return NetworkStrength.poor
    if percentage < 50:
      return NetworkStrength.moderate
    if percentage < 75:
      return NetworkStrength.good
    return NetworkStrength.great

  def get_network_strength(self, network_type):
    with self._lock:
      if network_type == NetworkType.wifi:
        if out := self._run_nmcli(["-t", "-f", "IN-USE,SIGNAL", "dev", "wifi"]):
          for line in out.splitlines():
            if line.startswith('*') and len(parts := line.split(':')) > 1:
              return self.parse_strength(int(parts[-1]))
      elif network_type != NetworkType.none:
        if quality := self._modem_generic().get("signal-quality", {}).get("value", 0):
          return self.parse_strength(int(quality))
    return NetworkStrength.unknown

  def get_network_metered(self, network_type) -> bool:
    return network_type in (NetworkType.cell2G, NetworkType.cell3G, NetworkType.cell4G, NetworkType.cell5G)

  def get_modem_version(self):
    with self._lock:
      return str(self._modem_generic().get("revision", "")) or None

  def get_modem_temperatures(self):
    with self._lock:
      try:
        res = subprocess.run(["mmcli", "-m", "0", "--command=AT+QTEMP"],
                             capture_output=True, text=True, timeout=5).stdout
        if "response: '" in res:
          return list(map(int, res.split("response: '")[1].split("'")[0].split(' ')[1].split(',')))
      except (IndexError, ValueError, Exception):
        pass
    return []

  def get_modem_data_usage(self):
    try:
      with open("/sys/class/net/wwan0/statistics/tx_bytes") as f:
        tx = int(f.read().strip())
      with open("/sys/class/net/wwan0/statistics/rx_bytes") as f:
        rx = int(f.read().strip())
      return tx, rx
    except Exception:
      return -1, -1

  def _modem_data_rates_bps(self, tx: int, rx: int) -> tuple[float, float] | None:
    """Compute instantaneous tx/rx rates from byte-counter deltas."""
    if tx < 0 or rx < 0:
      self._last_usage_sample = None
      return None

    now = time.monotonic()
    prev = self._last_usage_sample
    self._last_usage_sample = (now, tx, rx)
    if prev is None:
      return 0.0, 0.0

    prev_t, prev_tx, prev_rx = prev
    dt = now - prev_t
    if dt <= 0:
      return None

    dtx = tx - prev_tx
    drx = rx - prev_rx
    if dtx < 0 or drx < 0:
      # Counter reset/rollover.
      return None
    return dtx / dt, drx / dt

  def get_networks(self):
    r = {}
    if (wlan := iwlist.scan()) is not None:
      r['wlan'] = wlan
    if (lte := self.get_network_info()) and 'LTE' in (ex := lte['extra']):
      ex_list = ex.split(',')
      try:
        r['lte'] = [{
          "mcc": int(ex_list[3]),
          "mnc": int(ex_list[4]),
          "cid": int(ex_list[5], 16),
          "nmr": [{"pci": int(ex_list[6]), "earfcn": int(ex_list[7])}],
        }]
      except (ValueError, IndexError):
        pass
    return r

  # -- modem / hardware config --

  def shutdown(self):
    subprocess.run(["sudo", "poweroff"], check=False)

  def get_thermal_config(self):
    return ThermalConfig(
      cpu=[ThermalZone("bigcore0-thermal", 1000), ThermalZone("bigcore1-thermal", 1000)],
      gpu=[ThermalZone("gpu-thermal", 1000), ThermalZone("npu-thermal", 1000)],
      memory=ThermalZone("center-thermal", 1000),
      pmic=[ThermalZone("soc-thermal", 1000), ThermalZone("center-thermal", 1000)],
    )

  def set_power_save(self, powersave_enabled):
    # Policy 6 covers camerad and modeld. Its sysfs files remain present even
    # when both cores are offline, in which case the kernel rejects writes.
    def set_camera_governor(governor: str):
      policy = Path('/sys/devices/system/cpu/cpufreq/policy6')
      try:
        if (policy / 'affected_cpus').read_text().strip():
          sudo_write(governor, str(policy / 'scaling_governor'))
      except OSError:
        # CPU hotplug may race the governor write.
        return

    if powersave_enabled:
      set_camera_governor('schedutil')
    for i in range(5, 8):
      sudo_write('0' if powersave_enabled else '1', f'/sys/devices/system/cpu/cpu{i}/online')
    if not powersave_enabled:
      set_camera_governor('performance')
    for n in ('0', '4'):
      sudo_write('ondemand' if powersave_enabled else 'performance', f'/sys/devices/system/cpu/cpufreq/policy{n}/scaling_governor')

    # *** GPU (Mali): 300 MHz + simple_ondemand in power save, else 1000 MHz + performance ***
    _gpu_devfreq = "/sys/class/devfreq/fb000000.gpu"
    if os.path.isfile(f"{_gpu_devfreq}/governor"):
      if powersave_enabled:
        sudo_write("300000000", f"{_gpu_devfreq}/max_freq")
        sudo_write("simple_ondemand", f"{_gpu_devfreq}/governor")
      else:
        sudo_write("1000000000", f"{_gpu_devfreq}/max_freq")
        sudo_write("performance", f"{_gpu_devfreq}/governor")

  def get_gpu_usage_percent(self):
    try:
      with open("/sys/class/devfreq/fb000000.gpu/load", "r") as f:
        usage = f.read().strip()
        return int(float(usage.split("@")[0] if "@" in usage else usage))
    except Exception:
      return 0

  def get_npu_usage_percent(self):
    with open("/sys/kernel/debug/rknpu/load", "r") as f:
      npu_load = f.read().strip()

    try:
      return [int(x.split('%')[0]) for x in npu_load.split() if '%' in x]
    except ValueError:
      return [0, 0, 0]

  def initialize_hardware(self):
    os.system("sudo chmod -R a+r /sys/class/net/wwan0/statistics/")
    subprocess.run(["sudo", "chmod", "a+w", "/dev/kmsg"], check=False)
    subprocess.run(["nmcli", "device", "set", "wwan0", "managed", "no"], capture_output=True)

    sudo_write("f", "/proc/irq/default_smp_affinity")

    sudo_write("userspace", "/sys/class/devfreq/fdab0000.npu/governor")
    sudo_write("1000000000", "/sys/class/devfreq/fdab0000.npu/userspace/set_freq")
    sudo_write("userspace", "/sys/class/devfreq/dmc/governor")
    sudo_write("2112000000", "/sys/class/devfreq/dmc/userspace/set_freq")

  def configure_modem(self):
    from openpilot.common.params import Params
    # Tested - more AT commands cause SIM detection and modem hardware issues on the EC25 modem, do not add more even if they appear in openpilot code.

    if not (mid := self.find_modem_id()):
      return

    if self._sim_not_inserted():
      return print("Modem Setup: SIM not inserted")

    # Check for user set APN or use auto lookup
    if ((apn := Params().get("GsmApn")) and (apn_source := "manual")) or ((apn := self.lookup_apn()) and (apn_source := "auto")):
      print(f"{apn_source} APN: {apn}")
    else:
      return print("No APN found")

    def print_modem_setup(cmd, success):
      print(f"Modem Setup: {cmd} {'success' if success else 'fail'}")

    subprocess.run(["nmcli", "-w", "10", "device", "disconnect", "wwan0"], capture_output=True)  # stop NM wwan0 before mmcli owns APN

    nv_cmds = [
      {
        "target": "/nv/item_files/modem/mmode/ue_usage_setting",
        "val": "01",
        "is_file": True,
      },  # data-centric modem behaviour
      {
        "target": "5280",
        "val": "0102000000000000",
        "is_file": False,
      },  # disable voice + emergency call capability
      {
        "target": "/nv/item_files/ims/IMS_enable",
        "val": "00",
        "is_file": True,
      }   # disable IMS / VoLTE stack
    ]

    # NV AT read first, write only when the stored value is not already set.
    for nv in nv_cmds:
      t, v = nv["target"], nv["val"]
      if nv["is_file"]:
        r = f'AT+QNVFR="{t}"'
        w = f'AT+QNVFW="{t}",{v}'
        pattern = rf'\+QNVFR:\s*(?:"[^"]+",\s*)?{v}\b'
      else:
        r = f"AT+QNVR={t},0"
        w = f'AT+QNVW={t},0,"{v}"'
        pattern = rf'\+QNVR:\s*(?:\d+,\d+,\s*)?"?{v}"?\b'
      if (read_out := subprocess.run(["mmcli", "-m", mid, f"--command={r}"], capture_output=True, text=True).stdout) and re.search(pattern, read_out):
        print_modem_setup(r, True)
        continue
      print_modem_setup(w, "OK" in subprocess.run(["mmcli", "-m", mid, f"--command={w}"], capture_output=True, text=True).stdout)

    subprocess.run(["mmcli", "-m", mid, "--simple-disconnect"], capture_output=True, text=True)
    time.sleep(1)

    conn_cmd = f"--simple-connect=apn={apn},ip-type=ipv4"
    conn_ok = "error" not in subprocess.run(["mmcli", "-m", mid, conn_cmd], capture_output=True, text=True).stdout.lower()
    print_modem_setup(conn_cmd, conn_ok)
    if not conn_ok:
      return

    if not (b := self._get_bearer_info(mid)):
      return print("Modem Setup: bearer parse fail")
    addr, prefix, gw, dns1, dns2 = b

    def run_ip(args):
      cmd = ["ip", *args]
      print_modem_setup(" ".join(cmd), subprocess.run(["sudo"] + cmd, capture_output=True).returncode == 0)

    run_ip(["addr", "flush", "dev", "wwan0"])
    run_ip(["link", "set", "wwan0", "up"])
    run_ip(["addr", "replace", f"{addr}/{prefix}", "dev", "wwan0"])
    run_ip(["route", "replace", "default", "via", gw, "dev", "wwan0", "onlink", "metric", "2000"])

    # EC25 DNS program wwan0 via resolvectl if available
    if (dns1 or dns2) and (resolvectl := shutil.which("resolvectl")):
      dns_args = ["sudo", resolvectl, "dns", "wwan0"]
      if dns1:
        dns_args.append(dns1)
      if dns2:
        dns_args.append(dns2)
      print_modem_setup(" ".join(dns_args), subprocess.run(dns_args, capture_output=True).returncode == 0)
      domain_args = ["sudo", resolvectl, "domain", "wwan0", "~."]
      print_modem_setup(" ".join(domain_args), subprocess.run(domain_args, capture_output=True).returncode == 0)

  def get_cellular_display_status(self) -> dict:
    tx, rx = self.get_modem_data_usage()
    out = {
      "sim_present": False,
      "data_session_up": False,
      "modem_state": "unknown",
      "technology": None,
      "operator": None,
      "wwan_tx_bytes": tx,
      "wwan_rx_bytes": rx,
      "summary": "Unknown",
    }

    with self._lock:
      try:
        sim = self.get_sim_info()
        modem_generic = self._modem_generic()
        if not modem_generic:
          out["summary"] = "Modem unavailable"
          out["modem_state"] = "unavailable"
          self._last_cellular_summary = out["summary"]
          return out

        out["sim_present"] = True
        state = modem_generic.get("state", "unknown").lower()
        out["modem_state"] = state.upper()

        ninfo = self.get_network_info()
        if ninfo:
          out["technology"] = ninfo.get("technology")
          out["operator"] = ninfo.get("operator")

        data_up = bool((sim or {}).get("data_connected")) or state == "connected"
        out["data_session_up"] = data_up
        reg_state = str(self._modem_3gpp().get("registration-state", "")).lower()

        # Keep UI status short and stable.
        transient_states = {"unknown", "initializing", "initialising", "enabling", "enabled", "searching", "connecting", "disconnecting"}

        if state in transient_states:
          summary = "SIM not ready"
        elif state == "failed":
          summary = "SIM not inserted" if self._sim_not_inserted(modem_generic) else "Modem error"
        elif state == "locked":
          summary = "SIM locked"
        elif state in ("disabled", "disabling"):
          summary = "Modem disabled"
        elif reg_state == "denied":
          summary = "SIM rejected"
        elif state == "registered" and not data_up:
          summary = "Registered, not active"
        elif state == "connected" or data_up:
          summary = "Connected"
          if (rates := self._modem_data_rates_bps(tx, rx)) is not None:
            tx_bps, rx_bps = rates
            summary += f" | TX {tx_bps/1024:.1f} KB/s | RX {rx_bps/1024:.1f} KB/s"
        else:
          summary = "SIM Not Ready"

        out["summary"] = summary
        if state not in transient_states:
          self._last_cellular_summary = summary
        return out
      except Exception:
        out["summary"] = "Unknown"
        return out

  def has_internal_panda(self):
    return True


  def reset_internal_panda(self):
    # Do not pulse STM32 NRST from the RK3588 (KA2 GPIO). MCU reset can drop VCC4V0_CORE.
    pass

  def recover_internal_panda(self):
    pass

if __name__ == "__main__":
  t = HardwareKa2()
  t.configure_modem()
  t.initialize_hardware()
  t.set_power_save(False)
