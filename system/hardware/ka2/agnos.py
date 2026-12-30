#!/usr/bin/env python3
"""Run the KA2 updater from the checkout that owns this legacy entry point."""

import os
import sys
from pathlib import Path


if __name__ == "__main__":
  checkout = Path(__file__).resolve().parents[3]
  updater = checkout / "openpilot/common/hardware/ka2/agnos.py"
  os.execv(sys.executable, [sys.executable, str(updater), *sys.argv[1:]])
