#!/usr/bin/env bash
# Start the dashboard backend in simulation mode (no hardware).
# Extra arguments are passed through, e.g.:
#   bash scripts/run_backend.sh --port 8001
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
exec python dashboard/backend/main.py --mode simulate "$@"
