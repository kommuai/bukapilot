#!/usr/bin/env bash
# KA2: one-shot platform bring-up after checkout (paths, deps, optional encoder rebuild).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [[ ! -f /KA2 ]]; then
  echo "error: run on KA2 (/KA2 marker missing)" >&2
  exit 1
fi

echo "[1/5] Python venv + build deps"
"$ROOT/tools/ka2_setup_build_venv.sh"

echo "[2/5] Bring-up contract checks"
export PYTHONPATH="$ROOT/openpilot:$ROOT:$ROOT/opendbc_repo:$ROOT/panda"
/usr/local/venv/bin/python3 "$ROOT/tools/ka2_bringup_verify.py"

echo "[3/5] Rebuild encoderd (livestream RGA fixes)"
export UV_CACHE_DIR="${UV_CACHE_DIR:-/data/uv-cache}"
"$ROOT/.venv/bin/scons" -u -j"$(nproc)" openpilot/system/loggerd/encoderd

echo "[4/5] Ensure log roots exist"
/usr/local/venv/bin/python3 - <<'PY'
from openpilot.common.hardware.hw import Paths
import os
for p in (Paths.log_root(), Paths.swaglog_root()):
    os.makedirs(p, exist_ok=True)
    print("ok", p)
PY

echo "[5/5] Manager restart (single instance)"
pkill -f './manager.py' 2>/dev/null || true
sleep 2
cd "$ROOT/openpilot/system/manager"
export PYTHONPATH="$ROOT:$ROOT/opendbc_repo:$ROOT/panda"
nohup /usr/local/venv/bin/python3 ./manager.py >/tmp/manager_bringup.log 2>&1 &
sleep 8
pgrep -af 'manager.py|hardwared|uploader|appbridged|pandad' | grep -v bash || true

echo "done — tail /tmp/manager_bringup.log and /data/log/swaglog.* for errors"