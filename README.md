# Modular Five-Finger Robotic Hand Platform

Firmware, computer vision, web dashboard and digital twin for a modular
five-finger robotic hand with independent servo fingers, current/contact
monitoring, safety arbitration, gestures, simulation and automated tests.

> **Status:** software and simulation only. No physical board, servos or
> webcam were available on the development machine. Simulation telemetry is
> always labelled `simulated: true`. Do not treat simulated results as
> hardware validation.

## Repository layout

```text
firmware/            ESP32-C6 non-blocking C++ firmware (PlatformIO)
vision/              OpenCV + MediaPipe hand tracking → servo commands
dashboard/           FastAPI backend + dependency-free browser dashboard
digital_twin/        ROS 2 bridge, joint mapping, placeholder URDF, browser viewer
robot_description/   Placeholder URDF, RViz config, mesh notes
shared/              Shared finger config, built-in gestures, protocol spec
docs/                Hardware mapping, calibration, architecture, troubleshooting
scripts/             Run/test helper scripts
tests/               Simulation, protocol, vision, digital-twin, firmware tests
```

## Quick start (simulation)

Requirements: Python 3.10+, Node not required for the dashboard.

```bash
python -m pip install -r dashboard/backend/requirements.txt
python -m pip install -r vision/requirements.txt

# 1. Start the backend in simulation mode
python dashboard/backend/main.py --mode simulate
# Open http://127.0.0.1:8000/

# 2. Optional: vision with synthetic landmarks (no camera)
#    First select CAMERA mode and enable fingers in the dashboard.
python vision/main.py --source synthetic --start-tracking --no-display --max-frames 150
```

Helper scripts:

```bash
bash scripts/run_backend.sh          # simulation backend on 127.0.0.1:8000
bash scripts/run_vision.sh --source synthetic --start-tracking --no-display --max-frames 150
bash scripts/run_tests.sh            # all Python suites + firmware host harness
```

Real hardware:

```bash
python dashboard/backend/main.py --mode serial --serial COM5 --baud 115200
# or --mode tcp --tcp-host 192.168.4.50 --tcp-port 8765
```

Firmware build (PlatformIO):

```bash
python -m platformio run -d firmware
python -m platformio run -d firmware -t upload
```

## Key design facts

- **MCU:** PCB Cupid Glyph C6 / ESP32-C6-MINI-1-N4, identified from the
  schematic. Pin map is centralized in `firmware/src/hardware_config.h`.
- **Servo outputs:** GPIO 9, 15, 16, 0, 7 (Servo_1..5).
- **Current sense:** GPIO 3, 4, 5, 2, 1 (CS_1..5), low-side shunt bank
  `1 Ω || 2.2 Ω || 4.7 Ω || 10 Ω = 0.5658 Ω`, no amplifier, nominal 1.9 V ADC
  full scale at 6 dB attenuation.
- **Inputs:** GPIO 8, 6, 17, 18, 14 (I1..I5), active-low with external 4.7 kΩ
  pull-ups. External LED net is GPIO23 (not the on-board LED on GPIO14).
- **No I2C bus:** GPIO4/5 are CS_2/CS_3. UART0 pins are Servo_3/I3, so the
  firmware uses USB CDC.
- **Open-loop only:** there is no position feedback. Telemetry reports
  `position_feedback_available: false`; commanded/estimated position is the
  trajectory reference.
- **Current is not Newtons:** current monitoring is a contact/load estimate.
  `estimated_force_n` stays `null` unless an external force calibration is
  supplied.
- **Safety:** e-stop > hardware faults > manual > camera > gesture. One active
  motion source. Overcurrent stops only the affected finger and never increases
  effort. Boot state is `SAFE` with all fingers disabled/relaxed. No hardware
  power switching exists.
- **Placeholders:** all mechanical limits, open/closed angles, pulse limits,
  current thresholds, ADC calibration and the URDF are placeholders because the
  CAD image has no dimensions. Calibrate on the real assembly.

## Documentation

- `shared/protocol.md` — controller protocol, commands, telemetry, backend API.
- `docs/hardware_mapping.md` — schematic evidence, pin map, shunt/ADC math,
  unresolved hardware items.
- `docs/calibration.md` — servo, current baseline, force, vision and twin
  calibration.
- `docs/architecture.md` — firmware, vision, backend, dashboard, twin, tests.
- `docs/troubleshooting.md` — common failures and environment limits.
- `firmware/README.md`, `vision/README.md`, `dashboard/README.md`,
  `digital_twin/README.md`, `tests/README.md`.

## Verification status

Observed on the development machine:

- PlatformIO firmware build for ESP32-C6 succeeds.
- Python test suites pass: simulation, protocol, vision (synthetic; real
  MediaPipe test skipped), digital twin.
- Synthetic vision ran end-to-end against the simulated backend and moved all
  five fingers; contact was detected.
- Dashboard loaded in the browser preview against the simulated backend with no
  console errors. Mode switching, Close and Jog moved the fingers. The twin
  viewer connected and updated joint values.

Not verified here:

- No physical board, servos, power supply or webcam; no hardware testing.
- Firmware host C++ harness compiles cleanly and passed 12,791 / 12,791
  checks when loaded as a Python extension copy; Windows Application Control
  intermittently blocks the freshly built `.exe`/`.dll` (`WinError 4551`).
- MediaPipe native library was blocked by the same policy; real-hand tracking
  was not executed.
- ROS 2 is not installed; the bridge/launch file were not built or launched.
- The dashboard and twin viewer were checked in the browser preview, but a
  manual review on a full desktop screen is still recommended.
- The real URDF was not supplied; only the placeholder URDF exists.
