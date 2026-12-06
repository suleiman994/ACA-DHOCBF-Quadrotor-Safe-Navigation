#!/usr/bin/env bash
# Source only. No modifications to PX4 or system packages.
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
OFFICIAL="$PX4_DIR/Tools/simulation/gz/models"
[[ -d "$OFFICIAL/x500_depth" ]] || { echo "Official models missing at $OFFICIAL" >&2; return 1; }
export GZ_SIM_RESOURCE_PATH="$ROOT/models:$OFFICIAL:$PX4_DIR/Tools/simulation/gz/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export SDF_PATH="$ROOT/models:$OFFICIAL${SDF_PATH:+:$SDF_PATH}"
# PX4 builds custom optional motor failure plugin in a version-dependent location.
if [[ -d "$PX4_DIR/build/px4_sitl_default" ]]; then
  while IFS= read -r -d '' f; do
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$(dirname "$f")${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
  done < <(find "$PX4_DIR/build/px4_sitl_default" -name '*MotorFailurePlugin*.so' -print0)
fi
