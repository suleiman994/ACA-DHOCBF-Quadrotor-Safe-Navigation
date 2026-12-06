#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
OUT=${1:-runs/direct_probe_$(date +%Y%m%d_%H%M%S)}
mkdir -p "$OUT"
[[ -x .venv/bin/python && -f build/libx500_full_bridge.so ]] || { echo 'Run bash setup.sh first'; exit 1; }
PID=''
cleanup(){ if [[ -n "$PID" ]]; then kill -TERM -- "-$PID" 2>/dev/null || true; for i in {1..30}; do kill -0 -- "-$PID" 2>/dev/null || break; sleep .2; done; kill -KILL -- "-$PID" 2>/dev/null || true; wait "$PID" 2>/dev/null || true; PID=''; fi; }
trap cleanup EXIT
trap 'exit 130' INT TERM
for MODE in unloaded loaded; do
    echo "START $MODE: native Gazebo motors, direct commands, no PX4"
    setsid bash scripts/start_world.sh "$MODE" > "$OUT/${MODE}_gazebo.log" 2>&1 & PID=$!
    export GZ_PARTITION=X500_FULL_V1
    READY=0
    for i in {1..60}; do
        if ! kill -0 "$PID" 2>/dev/null; then echo "Gazebo exited; inspect $OUT/${MODE}_gazebo.log"; exit 1; fi
        if timeout 3 gz service -l 2>/dev/null | grep -Fxq '/x500_v1/state'; then READY=1; break; fi
        sleep 1
    done
    [[ "$READY" == 1 ]] || { echo "Bridge not ready; inspect $OUT/${MODE}_gazebo.log"; exit 1; }
    EXTRA=(); [[ "$MODE" != loaded ]] || EXTRA+=(--loaded)
    .venv/bin/python scripts/probe.py "${EXTRA[@]}" --out "$OUT/$MODE" 2>&1 | tee "$OUT/${MODE}_probe.log"
    cleanup
    echo "END $MODE"
done
.venv/bin/python scripts/analyze_probe.py "$OUT"
