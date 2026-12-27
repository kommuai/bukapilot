#!/usr/bin/env python3
import sys
import os
import subprocess

# NOTE: Do NOT import anything here that needs be built (e.g. params)
from openpilot.common.basedir import BASEDIR
from openpilot.common.spinner import Spinner
from openpilot.common.text_window import TextWindow
from openpilot.common.hardware import HARDWARE, AGNOS, KA2

def build() -> None:
  spinner = Spinner() if not KA2 else None
  if spinner is not None:
    spinner.update_progress(0, 100)

  HARDWARE.set_power_save(False)
  if AGNOS:
    os.sched_setaffinity(0, range(8))  # ensure we can use the isolcpus cores

  scons_bin = os.path.join(BASEDIR, ".venv", "bin", "scons")
  scons_command = scons_bin if KA2 and os.path.isfile(scons_bin) else "scons"
  build_env = {**os.environ, "PWD": BASEDIR}
  if KA2:
    build_env["OPENPILOT_BUILD_GUI"] = "0"
    if scons_command == scons_bin:
      build_env["PATH"] = os.pathsep.join((os.path.dirname(scons_bin), build_env.get("PATH", "")))

  # building with all cores can result in using too much memory, so retry serially
  compile_output: list[bytes] = []
  for parallelism in ([], ["-j4"], ["-j1"]):
    compile_output.clear()
    with subprocess.Popen([scons_command, *parallelism], cwd=BASEDIR, env=build_env, stderr=subprocess.PIPE) as scons:
      assert scons.stderr is not None

      # Read progress from stderr and update spinner
      while scons.poll() is None:
        try:
          line = scons.stderr.readline()
          if line is None:
            continue
          line = line.rstrip()

          prefix = b'progress: '
          if line.startswith(prefix):
            progress = float(line[len(prefix):])
            if spinner is not None:
              spinner.update_progress(100 * min(1., progress / 100.), 100.)
          elif len(line):
            compile_output.append(line)
            print(line.decode('utf8', 'replace'))
        except Exception:
          pass

      # Drain and close the pipe before retrying or returning.
      for line in scons.stderr.read().split(b'\n'):
        line = line.rstrip()
        if len(line):
          compile_output.append(line)

    if scons.returncode == 0:
      break

  os.sync()

  if scons.returncode != 0:
    # Build failed log errors
    error_s = b"\n".join(compile_output).decode('utf8', 'replace')

    # Show TextWindow
    if spinner is not None:
      spinner.close()
    if not os.getenv("CI") and not KA2:
      with TextWindow("openpilot failed to build\n \n" + error_s) as t:
        t.wait_for_exit()
    sys.exit(1)

if __name__ == "__main__":
  build()
