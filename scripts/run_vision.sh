#!/usr/bin/env bash
# Start the vision app. Arguments are passed to vision/main.py.
# Real camera:      bash scripts/run_vision.sh --start-tracking
# Synthetic smoke:  bash scripts/run_vision.sh --source synthetic --start-tracking --no-display --max-frames 150
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
exec python vision/main.py "$@"
