# Handover — Modular Five-Finger Robotic Hand Platform

**Project:** Modular Five-Finger Robotic Hand Platform
**Repository root:** `E:\HH 4.0`
**Date:** December 17, 2026
**Status:** Software and simulation complete. No hardware was available on the
development machine. Simulated telemetry is always labelled `simulated: true`.
Do not treat simulated results as hardware validation.

This file is a fresh handover of everything built, from the start of the
project to the current state. It is written for a new owner who takes over
the project.

## 1. What the project is

A complete platform for a modular five-finger robotic hand. It includes:

- ESP32-C6 firmware (non-blocking C++) for five independent servo fingers.
- A computer-vision app (OpenCV + MediaPipe) that tracks a human hand and
  maps finger flexion to servo angles.
- A FastAPI backend that is the single owner of the controller link.
- A dependency-free browser dashboard for manual control, gestures, calibration,
  current monitoring and saved poses.
- A digital twin: a ROS 2 bridge, a joint mapping file, a placeholder URDF and
  a browser viewer.
- A protocol-compatible simulator used when no hardware is connected.
- Automated tests for simulation, protocol, vision, digital twin and firmware.
- Documentation for hardware mapping, calibration, architecture and troubleshooting.

The five fingers are Thumb, Index, Middle, Ring and Little (IDs 1..5).

## 2. Repository layout

```
firmware/            ESP32-C6 non-blocking C++ firmware (PlatformIO)
vision/              OpenCV + MediaPipe hand tracking -> servo commands
dashboard/           FastAPI backend + dependency-free browser dashboard
digital_twin/        ROS 2 bridge, joint mapping, placeholder URDF, browser viewer
robot_description/   Placeholder URDF, RViz config, mesh notes (under digital_twin)
shared/              Shared finger config, built-in gestures, protocol spec
docs/                Hardware mapping, calibration, architecture, troubleshooting
scripts/             Run and test helper scripts
tests/               Simulation, protocol, vision, digital-twin, firmware tests
```

## 3. Hardware (identified from schematic)

- MCU: PCB Cupid Glyph C6 (GD002), ESP32-C6-MINI-1-N4. 4 MB flash, 160 MHz.
- Servo PWM outputs (GPIO): 9, 15, 16, 0, 7 (Servo_1..5).
- Current sense inputs (GPIO): 3, 4, 5, 2, 1 (CS_1..5), ADC1 channels.
- Digital inputs (GPIO): 8, 6, 17, 18, 14 (I1..I5), active-low, 4.7 kOhm pull-ups.
- External LED net: GPIO 23 (not the on-board LED on GPIO14).
- No I2C bus: GPIO4/5 are CS_2/CS_3.
- UART0 pins GPIO16/17 are Servo_3/I3, so firmware uses USB CDC.
- Current sensing: low-side shunt bank 1 || 2.2 || 4.7 || 10 Ohm = 0.5658 Ohm,
  no amplifier, 12-bit ADC at 6 dB attenuation, nominal full scale 1.9 V.
- Conservative overcurrent limits: Thumb/Index/Middle 0.70 A, Ring 0.65 A,
  Little 0.60 A.
- All mechanical limits, pulse limits, current thresholds and ADC calibration
  are placeholders. Calibrate on the real assembly.

All hardware facts are centralized in `firmware/src/hardware_config.h`. The
control code never hard-codes a GPIO. A static_assert fails the build if any
two functions share a GPIO.

## 4. Key design facts

- Open-loop only: no position feedback. Telemetry reports
  `position_feedback_available: false`. Commanded/estimated position is the
  trajectory reference.
- Current is a contact/load estimate, not calibrated Newtons. `estimated_force_n`
  stays null unless an external force calibration is supplied.
- Safety priority: e-stop > hardware faults > manual > camera > gesture.
- One active motion source at a time, enforced by the mode/source arbiter.
- Overcurrent stops only the affected finger and never increases effort.
- Boot state is SAFE: all fingers disabled and relaxed, no PWM until enabled.
- No hardware power switching: disable/relax only stop PWM output.
- Firmware calibration is RAM-only and is not saved to NVS. Re-apply after
  reboot. Dashboard saved poses are persisted by the backend.
- Simulator is always labelled `simulated: true`.

## 5. Firmware

- Language: C++. Framework: PlatformIO, Arduino-ESP32 core 3.x.
- Target: `espressif32@^8.0.0`, board `esp32-c6-devkitm-1`.
- Build flags force USB CDC (`ARDUINO_USB_CDC_ON_BOOT=1`, `ARDUINO_USB_MODE=1`).
- PlatformIO build succeeds on the development machine. No board was available,
  so flashing and hardware behavior were not tested.

Modules (all in `firmware/src/`):

- `hardware_config.h` — authoritative MCU, pin, shunt, ADC, PWM, transport
  constants.
- `config/finger_1.h` .. `finger_5.h` — per-finger placeholder config.
- `finger_config.*` — config structs and validation.
- `types.*` — enums, result codes, string conversions.
- `hal.h`, `hal_esp32.*` — hardware abstraction (Arduino/ESP32).
- `MotionPlanner.*` — linear, trapezoid and S-curve trajectories.
- `ServoManager.*` — LEDC PWM output, attach/detach, pulse limits.
- `CurrentMonitor.*` — ADC to shunt voltage to current, filter, contact/load,
  overcurrent.
- `Calibration.*` — open/closed/limits helpers and fraction mapping.
- `FingerController.*` — one finger: planner, servo, current, fault, calibration.
- `SafetyManager.*` — e-stop latch, camera watchdog, loss behavior.
- `ControlArbiter.*` — mode/source rules and priority.
- `GestureLibrary.*` — built-in gestures and custom poses.
- `HandController.*` — five-finger coordinator and command handlers.
- `Communication.*` — newline JSON protocol parser/emitter.
- `main.cpp` — Arduino setup/loop.

Safety behavior:

- Boot state SAFE; all fingers disabled/relaxed; no PWM until enabled.
- Priority: e-stop > hardware faults > manual > camera > gesture.
- One active motion source, enforced by arbitration.
- Overcurrent latches a per-finger fault, stops that finger, holds its output
  attached, leaves other fingers working. Never increases effort.
- E-stop latches from any source, stops/disables all fingers, enters SAFE.
- Camera watchdog: 750 ms without a camera command triggers hold or stop.
- No hardware power switch; disable/relax only stop PWM output.
- No position feedback claimed.

## 6. Vision

- Language: Python. Libraries: OpenCV, MediaPipe Hand Landmarker.
- Pipeline:
  1. `hand_tracker.py` — MediaPipe Hand Landmarker, handedness/confidence filter.
  2. `finger_angle.py` — geometric joint-angle flexion for thumb..little.
  3. `calibration.py` — two-point open/closed raw range, saved to
     `vision/calibration.json`.
  4. `motion_mapper.py` — human to servo mapping, inversion, EMA smoothing,
     deadband, slew limit, loss timeout, recovery frames, hold/stop safe behavior.
  5. `communication.py` — backend WebSocket (default), direct serial or TCP.
     Sends SET_POSITIONS, STOP, EMERGENCY_STOP, PING.
- Loss of hand: after `loss_timeout_s`, applies hold (keep last command) or
  stop (send STOP once). Recovery requires `recovery_frames` valid frames.
- The camera cannot change modes. The operator selects CAMERA in the dashboard.
- `--source synthetic` runs without a camera using synthetic landmarks and is
  clearly labelled as simulation.
- Config: `vision/config.yaml`. Mapping and shaping controls are there.
- Model file: `vision/models/hand_landmarker.task` (included; downloaded if
  missing).
- Limits observed: no webcam; MediaPipe native library blocked by Windows
  Application Control (WinError 4551). Synthetic pipeline ran end-to-end against
  the simulated backend and moved all five fingers with contact detected.

## 7. Dashboard backend

- Language: Python. Framework: FastAPI.
- Single owner of the controller link (`dashboard/backend/device.py`).
- Modes: simulate, serial, tcp.
- Simulator: `dashboard/backend/sim_hand.py`, protocol-compatible,
  `simulated: true`.
- WebSockets: `/ws/dashboard` (browser), `/ws/vision` (camera, forced
  source=camera, restricted commands), `/ws/twin` (read-only).
- REST: health, config, telemetry, command, poses, twin mapping.
- Persistence: `dashboard/backend/persistence.py` — JSONL session logging,
  pose store, advisory finger health flags.
- Static frontend at `/`, twin viewer at `/twin/`.
- Options: `--host`, `--port`, `--data-dir`, `--robot-config`, `--frontend`,
  `--twin-dir`, `--no-log`.

REST summary:

- GET /api/health, GET /api/config, GET /api/telemetry
- POST /api/command
- GET/POST /api/poses, DELETE /api/poses/{name}
- GET /api/twin/mapping

## 8. Dashboard frontend

- Dependency-free HTML/CSS/JS in `dashboard/frontend/`.
- Five finger panels: position slider and numeric input, Open/Close/Stop,
  Enable/Disable, Relax, jog buttons with increments 0.5/1/2/5/10 degrees and
  adjustable jog speed, live current graph, contact/fault/calibration indicators.
- Clearly separates commanded/trajectory-reference position from estimated
  open-loop state. Permanent open-loop notice.
- Global controls: Open all, Close all, Stop all, Relax all, Enable all,
  Reset faults, grip profile (gentle/normal/firm), camera loss behavior
  (hold/stop), emergency stop and clear e-stop.
- Modes: Manual, Camera, Gesture, Twin, Calibration, Safe.
- Gesture library, saved poses (persisted by backend), calibration panel,
  session event feed.
- Simulation watermark when telemetry has `simulated: true`.
- Desktop layout fits all five finger cards in one row without page scroll
  at 1280x720, 1366x768 and 1440x900. Below 1081 px normal scrolling layout.
- Theme: plain light (gray background #f2f4f6, white cards, blue accent #0b5cab,
  red e-stop #b42318). No neon, gradients or glows.

## 9. Digital twin

Two independent visualization paths consuming the same read-only joint state:

1. ROS 2 + RViz2 (URDF path): robot_state_publisher loads the URDF, the
   modular_hand_bridge node converts telemetry into /joint_states, RViz2
   displays the robot model.
2. Browser viewer (optional): /twin/ draws a primitive placeholder hand with
   Three.js from /ws/twin telemetry. Convenience preview, not a URDF renderer.

Joint transformation:

```
joint_angle_rad = direction * (servo_angle_deg - zero_offset_deg) * (pi/180) + offset_rad
```

Then clamped to lower_rad/upper_rad when clamp_to_limits is true. Implemented
in `digital_twin/ros2_bridge/modular_hand_bridge/joint_mapper.py` and mirrored
in `visualization/twin.js`.

- Mapping file: `digital_twin/joint_mapping.yaml`.
- ROS 2 package: `digital_twin/ros2_bridge/` (modular_hand_bridge, ament_python).
- Placeholder URDF: `digital_twin/robot_description/urdf/modular_hand.urdf`.
- Browser viewer served at /twin/. Vendored Three.js 0.160.0 (no CDN).
- The twin displays commanded/trajectory-reference angle, not a measured angle.
- ROS 2 was not installed on the development machine; bridge and launch file
  were syntax-checked and mapping unit-tested, not launched.

## 10. Shared and protocol

- `shared/finger_config.yaml` — shared semantic robot-finger description for
  simulator, dashboard, vision mapper and twin defaults. Firmware configs are
  authoritative for real hardware.
- `shared/gesture_library/builtin_gestures.yaml` — built-in gestures.
- `shared/protocol.md` — controller protocol, commands, telemetry, backend API.

Protocol highlights:

- Newline-delimited JSON. One object per line. Firmware request buffer 768 bytes.
- Modes: MANUAL, CAMERA, GESTURE, DIGITAL_TWIN, CALIBRATION, SAFE.
- Sources: manual, camera, gesture, twin, calibration, system.
- Priority: e-stop > hardware faults > manual > camera > gesture.
- Full command and telemetry schema in shared/protocol.md.

## 11. Tests

Run all: `bash scripts/run_tests.sh`

Or individually:

- `python -m pytest tests/simulation -q`
- `python -m pytest tests/protocol -q`
- `python -m pytest tests/vision -q`
- `python -m pytest tests/digital_twin -q`
- `bash tests/firmware/run_firmware_tests.sh`

Suites:

- tests/simulation — direct deterministic SimulatedHand model tests (no HTTP).
- tests/protocol — FastAPI backend REST/WebSocket, protocol validation,
  telemetry, events, logging, twin feed.
- tests/vision — flexion, calibration, mapping, smoothing, loss/recovery,
  synthetic pipeline.
- tests/digital_twin — mapping, URDF structure, bridge helpers, twin API/WS.
- tests/firmware — host C++ harness for the portable firmware core.

Last observed result on the development machine:

- Python suites: 41 passed, 1 skipped (real MediaPipe test skipped).
- Firmware host harness: compiled cleanly with -Wall -Wextra -Werror and passed
  12,791 / 12,791 checks when loaded as a Python extension copy. Direct
  .exe/.dll execution was intermittently blocked by Windows Application Control
  (WinError 4551).

## 12. How to run (simulation)

Requirements: Python 3.10+.

```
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

```
bash scripts/run_backend.sh          # simulation backend on 127.0.0.1:8000
bash scripts/run_vision.sh --source synthetic --start-tracking --no-display --max-frames 150
bash scripts/run_tests.sh            # all Python suites + firmware host harness
```

Real hardware:

```
python dashboard/backend/main.py --mode serial --serial COM5 --baud 115200
# or --mode tcp --tcp-host 192.168.4.50 --tcp-port 8765
```

Firmware build (PlatformIO):

```
python -m platformio run -d firmware
python -m platformio run -d firmware -t upload
```

## 13. Verification status

Observed on the development machine:

- PlatformIO firmware build for ESP32-C6 succeeds.
- Python test suites pass: simulation, protocol, vision (synthetic; real
  MediaPipe test skipped), digital twin.
- Synthetic vision ran end-to-end against the simulated backend and moved all
  five fingers; contact was detected.
- Dashboard loaded in the browser preview against the simulated backend with no
  console errors. Mode switching, Close and Jog moved the fingers. The twin
  viewer connected and updated joint values.
- All five finger cards fit in one row on desktop (1280x720, 1366x768,
  1440x900) with no page scroll.
- UI uses a plain light theme (humanized; not AI-slop style).

Not verified here:

- No physical board, servos, power supply or webcam; no hardware testing.
- Firmware host C++ harness passed when loaded as a Python extension copy;
  direct .exe/.dll execution intermittently blocked by Windows Application
  Control (WinError 4551).
- MediaPipe native library blocked by the same policy; real-hand tracking not
  executed.
- ROS 2 not installed; bridge/launch file not built or launched.
- Dashboard and twin viewer checked in browser preview; manual review on a full
  desktop screen is still recommended.
- Real URDF not supplied; only placeholder URDF exists.

## 14. Known environment limits

- Windows Application Control intermittently blocks freshly built .exe/.dll
  with WinError 4551. Run firmware harness on an unrestricted machine or in CI.
- MediaPipe native library blocked by the same policy on the development
  machine.
- ROS 2 / colcon not installed.
- No physical board, servos or webcam available.

## 15. Open items and next steps for the new owner

1. Run `bash scripts/run_tests.sh` on an unrestricted machine for direct
   firmware harness execution.
2. Obtain the real URDF and update `digital_twin/joint_mapping.yaml` with real
   joint names, axes and limits. Replace the placeholder URDF.
3. Calibrate on real hardware: servo open/closed/limits, current baseline,
   force calibration (optional), ADC full-scale and zero-current offset.
4. Verify resistor power rating and 5 V servo supply capacity on the bench.
5. Run real camera tracking on an unrestricted machine; recalibrate vision
   two-point open/closed range.
6. Build and run the ROS 2 bridge with `colcon build` and
   `ros2 launch modular_hand_bridge twin.launch.py`.
7. Manual visual review of the dashboard and twin viewer on a full desktop
   screen.
8. Persist firmware calibration to NVS if reboot persistence is required
   (currently RAM-only by design).

## 16. Important cautions

- Do not treat simulated results as hardware validation.
- Do not claim position feedback; there is none.
- Do not interpret current or load_level as calibrated Newtons unless force
  calibration was explicitly set.
- Do not auto-increase servo effort on overcurrent.
- Do not switch servo power in software; there is no power-switch hardware.
- Keep GPIO mappings centralized in hardware_config.h; do not hard-code pins.
- Mark unresolved electrical/mechanical values as TODO and measure them.
- Preserve JS class/ID/data-role hooks when editing CSS/HTML (chip, badge,
  finger-card, contact-pill, mode-selector, summary-value, etc.).
- Bump the `?v=` query in the matching HTML when editing CSS/JS so browsers
  pick up the new assets.
