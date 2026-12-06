#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
N="${1:-3}"
[[ "$N" =~ ^[1-9][0-9]*$ ]] || { echo 'Use a positive repeat count'; exit 1; }
OUT=runs/ACA_S0_ABLATION
.venv/bin/python scripts/test_aca_ablation.py
bash run_estimated_ablation.sh --out "$OUT" --suite s0_ablation --seed 42 --repeats "$N"
.venv/bin/python summarize_s0_aca_ablation.py "$OUT"
zip -qr "$HOME/Downloads/X500_ACA_S0_ABLATION_RESULTS.zip" "$OUT"
printf '\nUpload: %s\n' "$HOME/Downloads/X500_ACA_S0_ABLATION_RESULTS.zip"
