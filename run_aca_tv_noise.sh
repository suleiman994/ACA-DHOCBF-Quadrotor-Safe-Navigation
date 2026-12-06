#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
N="${1:-3}"
PROFILE="${2:-unknown}"
[[ "$N" =~ ^[1-9][0-9]*$ ]] || { echo 'Use a positive repeat count'; exit 1; }
[[ "$PROFILE" == unknown || "$PROFILE" == known ]] || { echo 'Profile: unknown or known'; exit 1; }
[[ -x .venv/bin/python && -f build/libx500_full_bridge.so ]] || { echo 'Use the successful X500_V1_FullDynamics project'; exit 1; }
source scripts/env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
OUT="runs/ACA_S0_TV_${PROFILE}"
.venv/bin/python scripts/test_tv_noise.py
.venv/bin/python -u run_aca_tv_experiment.py --out "$OUT" --suite s0_ablation --seed 42 --repeats "$N" --profile "$PROFILE"
.venv/bin/python summarize_aca_tv.py "$OUT"
TARGET="$HOME/Downloads/X500_ACA_S0_TV_${PROFILE}_RESULTS.zip"
rm -f "$TARGET.tmp.zip"
zip -qr "$TARGET.tmp.zip" "$OUT" -x '*archived_*'
mv -f "$TARGET.tmp.zip" "$TARGET"
printf '\nUpload: %s\n' "$TARGET"
