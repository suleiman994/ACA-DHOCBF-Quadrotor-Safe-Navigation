#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source scripts/env.sh
N="${1:-3}"
[[ "$N" =~ ^[1-9][0-9]*$ ]] || { echo 'Use a positive repeat count'; exit 1; }
OUT=runs/ACA_WAREHOUSE_LARGE_V2_ABLATION
PY=.venv/bin/python
[[ -x "$PY" ]] || { echo 'Existing FullDynamics .venv not found'; exit 1; }
mkdir -p "$OUT"
"$PY" scripts/warehouse_large_preflight.py "$OUT/geometry_preflight.json"
"$PY" run_warehouse_large_ablation.py --out "$OUT" --seed 42 --repeats "$N" --dry-run
"$PY" scripts/test_aca_ablation.py
# Keep every completed algorithm trial, including failures; resume infra issues only.
rc=0
"$PY" run_warehouse_large_ablation.py --out "$OUT" --seed 42 --repeats "$N" || rc=$?
# Archive raw results before plotting. Do not let a plotting error lose results.
DEST="$HOME/Downloads/X500_ACA_WAREHOUSE_LARGE_V2_ABLATION_RESULTS.zip"
TMP="$HOME/Downloads/.X500_ACA_WAREHOUSE_LARGE_V2_ABLATION_RESULTS.tmp.zip"
rm -f "$TMP"
zip -qr "$TMP" "$OUT" -x '*archived_*'
mv -f "$TMP" "$DEST"
"$PY" summarize_warehouse_large_ablation.py "$OUT" || echo 'Optional summary failed; raw archive already saved.'
"$PY" analyze_estimated_ablation.py "$OUT" || echo 'Optional extended metrics failed; raw archive already saved.'
"$PY" plot_warehouse_large_trajectories.py "$OUT" || echo 'Optional plotting failed; raw archive already saved.'
if [[ -d "$OUT/analysis" ]]; then zip -qr "$DEST" "$OUT/analysis" || true; fi
printf '\nRaw results archive: %s\n' "$DEST"
if [[ "$rc" != 0 ]]; then echo 'Run stopped for infrastructure issue; inspect output and resume same command.'; fi
exit "$rc"
