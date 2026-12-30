#!/usr/bin/env bash
# KA2: /home is a small tmpfs; uv defaults fail with "No space left on device".
# Use project .venv (op.sh build) with cache and managed Python under /data.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

export UV_CACHE_DIR="${UV_CACHE_DIR:-/data/uv-cache}"
export UV_PYTHON_INSTALL_DIR="${UV_PYTHON_INSTALL_DIR:-/data/uv-python}"
mkdir -p "$UV_CACHE_DIR" "$UV_PYTHON_INSTALL_DIR"

if [[ ! -f /KA2 ]]; then
  echo "warning: /KA2 not found; this script is intended for KA2 devices" >&2
fi

PYTHON="${KA2_BUILD_PYTHON:-/usr/bin/python3.12}"
if [[ ! -x "$PYTHON" ]]; then
  PYTHON="/usr/bin/python3"
fi

uv venv --python "$PYTHON" "${UV_VENV_CLEAR:+--clear}"
uv sync --group standalone --python .venv/bin/python
# SConstruct imports ncurses; it is only in openpilot[tools], not standalone.
uv pip install --python .venv/bin/python comma-deps-ncurses

# cereal gen is Cap'n Proto 1.0.2; comma-deps-capnproto wheel ships 1.0.1 headers.
# KA2 images usually have matching libs under /usr/local (capnpc 1.0.x).
INC="$ROOT/.venv/lib/python3.12/site-packages/capnproto/install/include"
if [[ -d /usr/local/include/capnp ]] && [[ -d "$INC" ]] && ! [[ -L "$INC/capnp" ]]; then
  mv "$INC/capnp" "$INC/capnp.venv"
  mv "$INC/kj" "$INC/kj.venv"
  ln -sf /usr/local/include/capnp "$INC/capnp"
  ln -sf /usr/local/include/kj "$INC/kj"
fi

echo "OK: use $ROOT/.venv/bin/python or: source $ROOT/.venv/bin/activate"
.venv/bin/python -c "import nanobind, eigen, numpy; print('nanobind', nanobind.__version__)"