#!/usr/bin/env bash
set -e
set -x

# Avoid inheriting RELEASE mode from parent shells/CI.
# Release-sign Panda by default; set SIGN_PANDA_RELEASE=0 for debug firmware.
unset RELEASE

if [ -z "$RELEASE_BRANCH" ]; then
  echo "RELEASE_BRANCH is not set"
  exit 1
fi

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"
cd "$DIR"

# Resolve the source repo root from this script's checkout.
# This script builds into a separate BUILD_DIR to avoid wiping the checkout.
SOURCE_DIR="$(git -C "$DIR" rev-parse --show-toplevel)"
BUILD_DIR="${BUILD_DIR:-/data/openpilot-release}"

# Resolve release signing before deleting or building the output tree.
SIGN_PANDA_RELEASE="${SIGN_PANDA_RELEASE:-1}"
if [ "$SIGN_PANDA_RELEASE" = "1" ]; then
  PANDA_CERT="${PANDA_CERT:-/data/pandaextra/certs/release}"
  CERT_PATH="${CERT:-}"
  if [ -z "$CERT_PATH" ]; then
    if [ -f "$PANDA_CERT" ]; then
      CERT_PATH="$PANDA_CERT"
    elif [ -d "$PANDA_CERT" ]; then
      for c in \
        "$PANDA_CERT/release" \
        "$PANDA_CERT/release.pem" \
        "$PANDA_CERT/release.key" \
        "$PANDA_CERT/cert.pem" \
        "$PANDA_CERT/certificate.pem" \
        "$PANDA_CERT/signing.pem" \
        "$PANDA_CERT/signing.key"
      do
        if [ -f "$c" ]; then
          CERT_PATH="$c"
          break
        fi
      done
      if [ -z "$CERT_PATH" ]; then
        for c in "$PANDA_CERT"/*.pem; do
          [ -f "$c" ] || continue
          CERT_PATH="$c"
          break
        done
      fi
    fi
  fi
  if [ -z "$CERT_PATH" ] || [ ! -f "$CERT_PATH" ]; then
    echo "Missing panda signing certificate for RELEASE build."
    echo "Set CERT=/absolute/path/to/cert (file), or set PANDA_CERT to a cert file or directory."
    exit 1
  fi
fi

if [ "$BUILD_DIR" = "$SOURCE_DIR" ]; then
  echo "Refusing to build: BUILD_DIR equals SOURCE_DIR ($BUILD_DIR)"
  echo "Set BUILD_DIR to a different path, e.g. BUILD_DIR=/data/openpilot-release"
  exit 1
fi

# Kommu identity (overrides identity.sh in upstream script)
export GIT_COMMITTER_NAME="${GIT_COMMITTER_NAME:-Penyelidik Kereta}"
export GIT_COMMITTER_EMAIL="${GIT_COMMITTER_EMAIL:-bot@kommu.ai}"
export GIT_AUTHOR_NAME="${GIT_AUTHOR_NAME:-Penyelidik Kereta}"
export GIT_AUTHOR_EMAIL="${GIT_AUTHOR_EMAIL:-bot@kommu.ai}"

REMOTE_URL="${REMOTE_URL:-$(git -C "$SOURCE_DIR" remote get-url origin 2>/dev/null || true)}"
if [ -z "$REMOTE_URL" ]; then
  echo "REMOTE_URL is not set and no origin remote found in SOURCE_DIR"
  exit 1
fi

PROJECT_NAME="${PROJECT_NAME:-bukapilot}"

echo "[-] Setting up repo T=$SECONDS"
rm -rf "$BUILD_DIR"
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"
git init
git remote add origin "$REMOTE_URL"
git checkout --orphan "$RELEASE_BRANCH"

echo "[-] copying files T=$SECONDS"
RELEASE_FILES_SCRIPT="$DIR/release_files.py"
if [ ! -f "$RELEASE_FILES_SCRIPT" ]; then
  echo "Missing $RELEASE_FILES_SCRIPT"
  exit 1
fi
cd "$SOURCE_DIR"
"$RELEASE_FILES_SCRIPT" | xargs -0 cp -pR --parents -t "$BUILD_DIR" --

cd "$BUILD_DIR"

rm -f panda/board/obj/panda.bin.signed
rm -f panda/board/obj/panda_h7.bin.signed

VERSION=$(cat openpilot/common/version.h | awk -F[\"-]  '{print $2}')
echo "[-] committing version $VERSION T=$SECONDS"
# Kommu convention: mark release builds in version string
echo "#define COMMA_VERSION \"$VERSION-release\"" > openpilot/common/version.h
git add -f .
git commit -a -m "$PROJECT_NAME v$VERSION release"

# Build with the preinstalled AGNOS toolchain, matching build_release.sh.
if [ -d /usr/local/venv/bin ]; then
  export PATH="/usr/local/venv/bin:$PATH"
fi
if ! command -v scons >/dev/null 2>&1; then
  echo "SCons not found in the preinstalled AGNOS environment."
  exit 1
fi
SCONS="$(command -v scons)"
export PYTHONPATH="$BUILD_DIR"

# Kommu builds often run on-device; default to fewer jobs to avoid OOM.
if [ -z "${JOBS:-}" ]; then
  if [ -e /EON ] || [ -e /TICI ] || [ -e /AGNOS ]; then
    JOBS=4
  else
    JOBS="$(nproc)"
  fi
fi

# KA2 runtime needs modeld/dmonitoring OpenCL pieces available.
# Some minimal builds can lead to runtime clutil assertions:
# "program contains no kernel information".
# Default to full build on KA2; allow explicit opt-in to minimal.
if [ "${RELEASE_SCONS_MINIMAL:-0}" = "1" ]; then
  "$SCONS" -j"$JOBS" --minimal
else
  "$SCONS" -j"$JOBS"
fi

if [ "$SIGN_PANDA_RELEASE" = "1" ]; then
  CERT="$CERT_PATH" RELEASE=1 "$SCONS" -j"$JOBS" panda/
else
  "$SCONS" -j"$JOBS" panda/
fi

# Ensure no submodules in release
SUBMODULES="$(git submodule status)"
if [ -n "$SUBMODULES" ]; then
  echo "submodules found:"
  echo "$SUBMODULES"
  exit 1
fi

# Cleanup
find . -name '*.a' -delete
find . -name '*.o' -delete
find . -name '*.os' -delete
find . -name '*.pyc' -delete
find . -name 'moc_*' -delete
find . -name '__pycache__' -delete
rm -rf .sconsign.dblite Jenkinsfile release/
rm -rf panda/certs panda/crypto
rm -f openpilot/selfdrive/modeld/models/*.onnx*

find third_party/ -name '*x86*' -exec rm -r {} +
find third_party/ -name '*Darwin*' -exec rm -r {} +

# Restore third_party
git checkout third_party/

# Mark as prebuilt release
touch prebuilt

# Add built files to git
git add -f .

# Finalize commit message (same flow as upstream script)
git commit --amend -m "$PROJECT_NAME v$VERSION"

# Run tests (keep consistent with upstream; can be skipped via SKIP_TESTS=1)
if [ -z "${SKIP_TESTS:-}" ]; then
  cd "$BUILD_DIR"
  RELEASE=1 pytest -n0 -s openpilot/selfdrive/test/test_onroad.py
fi

echo "[-] done T=$SECONDS"
