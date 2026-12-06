#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source scripts/env.sh
bash scripts/verify_reference.sh
# Do not install or remove system packages. Reuse known working venv when available.
if [[ ! -x .venv/bin/python ]]; then python3 -m venv --system-site-packages .venv; fi
.venv/bin/python -m pip install 'numpy<2' scipy numba matplotlib
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
.venv/bin/python scripts/check_offline.py
.venv/bin/python scripts/check_cylinder.py
