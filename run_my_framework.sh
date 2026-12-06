#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
OUT="${1:-runs/CROWD_MY_FRAMEWORK_V6}"
exec bash run_crowd.sh --out "$OUT" --suite pilot --repeats 1
