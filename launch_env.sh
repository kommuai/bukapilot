#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  export AGNOS_VERSION="20.8"
fi

export STAGING_ROOT="/data/safe_staging"

# Keep the KA2 model daemons on the RKNN backend. The selector is ignored on
# other platforms and is inherited by modeld/dmonitoringmodeld at launch.
if [ -f /KA2 ]; then
  export KA2_RKNN_ENABLE="1"
fi
