#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export PYTHONDONTWRITEBYTECODE=1 LC_ALL=C.UTF-8
exec python3 tools/thermal_report.py --run "$@"
