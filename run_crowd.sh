#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
[[ -x .venv/bin/python && -f build/libx500_full_bridge.so ]] || { echo 'Use the existing working FullDynamics directory. No automatic installation.'; exit 1; }
source scripts/env.sh
cmake -S crowd_plugin -B crowd_plugin/build -DCMAKE_BUILD_TYPE=Release
cmake --build crowd_plugin/build -j2
exec .venv/bin/python run_crowd_benchmark.py "$@"
