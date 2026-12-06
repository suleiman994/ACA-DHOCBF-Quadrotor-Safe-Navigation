#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
[[ -x .venv/bin/python && -f build/libx500_full_bridge.so ]] || { echo 'Use existing FullDynamics project; no installation required.'; exit 1; }
source scripts/env.sh
exec .venv/bin/python -u run_static_crowd.py --out "${1:-runs/STATIC_CROWD_V1}" --suite pilot --repeats 1
