#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
(cd "$OFFICIAL" && sha256sum -c "$ROOT/reference/official_sha256.txt")
