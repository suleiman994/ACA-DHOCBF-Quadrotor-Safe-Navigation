#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ROOT/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_PARTITION=X500_FULL_V1
mode=${1:-unloaded}; case "$mode" in unloaded|loaded|mission) ;; *) exit 2;; esac
[[ -f "$ROOT/build/libx500_full_bridge.so" ]] || { echo 'Run setup.sh first'; exit 1; }
# no -r: start PAUSED; no PX4, no QGC motor publisher in this isolated partition.
exec gz sim -v 3 "$ROOT/worlds/direct_${mode}.sdf"
