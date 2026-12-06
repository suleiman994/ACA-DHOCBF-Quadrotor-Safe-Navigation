#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
# Exactly one proposed run; V3 baseline is not rerun or overwritten.
bash run_estimated_ablation.sh --out runs/ACA_S0_PILOT --suite pilot --scenario S0 --mode aca_dhocbf --repeats 1
.venv/bin/python compare_aca_v3.py runs/EST_ABLATION_V3 runs/ACA_S0_PILOT
zip -qr "$HOME/Downloads/X500_ACA_S0_RESULTS.zip" runs/ACA_S0_PILOT
printf '\nUpload: %s\n' "$HOME/Downloads/X500_ACA_S0_RESULTS.zip"
