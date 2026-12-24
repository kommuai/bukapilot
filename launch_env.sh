#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

# KA2 tracks a separate AGNOS image from comma devices. Keep the upstream
# default for TICI while selecting the Kommu image version on KA2.
if [ -z "${AGNOS_VERSION:-}" ]; then
  if [ -f /KA2 ]; then
    export AGNOS_VERSION="12.0.1"
  else
    export AGNOS_VERSION="20.8"
  fi
fi

export STAGING_ROOT="/data/safe_staging"

# Keep the KA2 model daemons on the RKNN backend. The selector is ignored on
# other platforms and is inherited by modeld/dmonitoringmodeld at launch.
if [ -f /KA2 ]; then
  export KA2_RKNN_ENABLE="1"
fi
