#!/usr/bin/env bash
# Compile the portable firmware core with a host C++ compiler and run tests.
# Usage: bash tests/firmware/run_firmware_tests.sh
#
# On Windows with Application Control, a freshly built EXE or DLL may be
# blocked by policy (WinError 4551). This script tries a shared library through
# Python first, then falls back to a native executable. If both are blocked it
# exits non-zero with a clear message.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

CXX="${CXX:-}"
CXX_BIN_DIR=""
if [ -z "$CXX" ]; then
  if [ -x "C:/Program Files/CodeBlocks/MinGW/bin/g++.exe" ]; then
    CXX="C:/Program Files/CodeBlocks/MinGW/bin/g++.exe"
    CXX_BIN_DIR="C:/Program Files/CodeBlocks/MinGW/bin"
  elif command -v g++ >/dev/null 2>&1; then
    CXX="$(command -v g++)"
    CXX_BIN_DIR="$(dirname "$CXX")"
  else
    echo "No C++ compiler found. Set CXX=/path/to/g++." >&2
    exit 1
  fi
elif [ -n "${CXX_BIN_DIR_OVERRIDE:-}" ]; then
  CXX_BIN_DIR="$CXX_BIN_DIR_OVERRIDE"
fi

OUT_DIR="$ROOT/tests/firmware/.build"
mkdir -p "$OUT_DIR"

SRCS=(
  tests/firmware/test_firmware.cpp
  firmware/src/types.cpp
  firmware/src/finger_config.cpp
  firmware/src/MotionPlanner.cpp
  firmware/src/ServoManager.cpp
  firmware/src/CurrentMonitor.cpp
  firmware/src/Calibration.cpp
  firmware/src/FingerController.cpp
  firmware/src/SafetyManager.cpp
  firmware/src/ControlArbiter.cpp
  firmware/src/GestureLibrary.cpp
  firmware/src/HandController.cpp
  firmware/src/Communication.cpp
)

COMMON_FLAGS=(-std=c++17 -Wall -Wextra -Werror -Ifirmware/src -Ifirmware/lib/ArduinoJson)

# Preferred on policy-restricted Windows: shared library + Python runner.
# Reuse an up-to-date DLL so a policy scan of a fresh binary is not repeated.
NEED_BUILD=1
if [ -f "$OUT_DIR/test_firmware.dll" ]; then
  if [ -z "$(find firmware/src tests/firmware/test_firmware.cpp -newer "$OUT_DIR/test_firmware.dll" -print -quit 2>/dev/null)" ]; then
    NEED_BUILD=0
  fi
fi
if [ "$NEED_BUILD" = "1" ]; then
  if ! "$CXX" -shared -DFIRMWARE_TEST_DLL "${COMMON_FLAGS[@]}" "${SRCS[@]}" -o "$OUT_DIR/test_firmware.dll" 2>"$OUT_DIR/dll_build.log"; then
    rm -f "$OUT_DIR/test_firmware.dll"
  fi
fi
if [ -f "$OUT_DIR/test_firmware.dll" ]; then
  if python tests/firmware/run_firmware_dll.py "$OUT_DIR/test_firmware.dll" "$CXX_BIN_DIR"; then
    exit 0
  else
    rc=$?
    if [ "$rc" -ne 2 ]; then
      exit "$rc"   # tests ran and failed
    fi
    echo "DLL execution blocked or unavailable; trying native test executable..." >&2
  fi
else
  echo "DLL build unavailable (see $OUT_DIR/dll_build.log); building native test executable..." >&2
fi

"$CXX" "${COMMON_FLAGS[@]}" "${SRCS[@]}" -o "$OUT_DIR/test_firmware.exe"
if "$OUT_DIR/test_firmware.exe"; then
  exit 0
else
  rc=$?
  echo "Firmware host tests could not run (exit $rc). On Windows, Application Control may block newly built binaries (WinError 4551). Run this script on an unrestricted machine or in CI." >&2
  exit "$rc"
fi
