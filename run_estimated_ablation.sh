#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
[[ -x .venv/bin/python && -f build/libx500_full_bridge.so ]] || { echo 'Use successful X500_V1_FullDynamics project (existing venv and bridge).'; exit 1; }
source scripts/env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
exec .venv/bin/python -u run_estimated_ablation.py "$@"
