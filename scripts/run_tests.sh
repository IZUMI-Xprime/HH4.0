#!/usr/bin/env bash
# Run all automated tests. Set SKIP_FIRMWARE=1 to skip the host C++ harness.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

status=0

run_suite() {
  local name="$1"
  shift
  echo "=== $name ==="
  "$@"
  local rc=$?
  echo "=== $name exit=$rc ==="
  if [ "$rc" -ne 0 ]; then
    status=1
  fi
}

run_suite "simulation" python -m pytest tests/simulation -q
run_suite "protocol" python -m pytest tests/protocol -q
run_suite "vision" python -m pytest tests/vision -q
run_suite "digital_twin" python -m pytest tests/digital_twin -q

if [ "${SKIP_FIRMWARE:-0}" = "1" ]; then
  echo "=== firmware skipped (SKIP_FIRMWARE=1) ==="
else
  run_suite "firmware" bash tests/firmware/run_firmware_tests.sh
fi

exit "$status"
