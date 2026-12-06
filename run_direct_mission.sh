#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
OUT=${1:-runs/direct_PD_$(date +%Y%m%d_%H%M%S)}
CTRL=${2:-PD}
[[ ! -e "$OUT" ]] || { echo "Output already exists: $OUT"; exit 2; }
mkdir -p "$OUT"
[[ -x .venv/bin/python && -f build/libx500_full_bridge.so ]] || { echo 'Run bash setup.sh first'; exit 1; }
export GZ_PARTITION=X500_FULL_V1
PID=''
cleanup(){ if [[ -n "$PID" ]]; then kill -TERM -- "-$PID" 2>/dev/null || true; for i in {1..30}; do kill -0 -- "-$PID" 2>/dev/null || break; sleep .2; done; kill -KILL -- "-$PID" 2>/dev/null || true; wait "$PID" 2>/dev/null || true; PID=''; fi; }
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid bash scripts/start_world.sh mission > "$OUT/gazebo.log" 2>&1 & PID=$!
READY=0
for i in {1..60}; do
    if ! kill -0 "$PID" 2>/dev/null; then echo "Gazebo exited; inspect $OUT/gazebo.log"; exit 1; fi
    if timeout 3 gz service -l 2>/dev/null | grep -Fxq '/x500_v1/state'; then READY=1; break; fi
    sleep 1
done
[[ "$READY" == 1 ]] || { echo "Bridge not ready; inspect $OUT/gazebo.log"; exit 1; }
echo "START $CTRL full mission — Home / A / B / Home. Do not press Play."
set +e
.venv/bin/python -u scripts/direct_mission.py --controller "$CTRL" --out "$OUT/mission" 2>&1 | tee "$OUT/mission.log"
RC=${PIPESTATUS[0]}
set -e
if [[ -f "$OUT/mission/flight.csv" ]]; then .venv/bin/python scripts/analyze_direct_mission.py "$OUT/mission" || true; fi
echo "Mission exit code: $RC. Gazebo remains paused for inspection. Press Ctrl+C to close."
while kill -0 "$PID" 2>/dev/null; do sleep 1; done
exit "$RC"
