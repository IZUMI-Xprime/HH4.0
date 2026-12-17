# Engineering Handover — Modular Five-Finger Robotic Hand Platform

**Project:** Modular Five-Finger Robotic Hand Platform (`HH 4.0`)  
**Repository Root:** `E:\HH 4.0` (`origin`: `https://github.com/IZUMI-Xprime/HH4.0.git`)  
**Date:** December 17, 2026  
**Controller Target:** PCB Cupid Glyph C6 (`GD002-Glyph-C6` / `ESP32-C6-MINI-1-N4`, verified live on `COM8`)

This document captures the full architecture, hardware bring-up, firmware, 3D vision pipeline, FastAPI backend, workbench UI, digital twin, tests, and remaining physical-bench items for handing over the project.

---

## 1. Current Operational Status

| Area | Status | Notes |
|---|---|---|
| **Firmware (`firmware/`)** | **Verified on Hardware** | Built cleanly with PlatformIO (`RAM: 19.3%`, `Flash: 79.7%`), flashed to ESP32-C6 on `COM8`, tested with real Servo 1 (`0.0°` actuation), all 5 finger limits set to `0.0° – 180.0°`. |
| **Host Firmware C++ Suite** | **Verified** | `tests/firmware/run_firmware_tests.sh` compiled cleanly (`-std=c++17 -Wall -Wextra -Werror`) and passed **12,801 / 12,801 checks**. |
| **Computer Vision (`vision/`)** | **Verified on PC Webcam** | Live `USB2.0 HD UVC WebCam` + MediaPipe 21-point 3D tracking + wrist frame (`pitch`/`roll`/`yaw`), `OpenCVHandDetector` fallback, fingertip/`POINTING` overlay, and `CAMERA`-mode-only webcam gating verified. |
| **Dashboard Backend & Simulator** | **Verified** | Single-owner serial (`COM8`), TCP, and protocol-compatible simulator (`simulated: true`); includes `/api/vision/status`, `/api/vision/frame`, `/api/vision/stream`, and synchronous mode-gating. |
| **Dashboard Frontend** | **Verified (HTTP / Assets)** | Plain light laboratory workbench UI (`?v=13`), `100vh` desktop zero-scroll layout (`1280x720`, `1366x768`, `1440x900`), mode-exclusive expanded **Camera View** constraining motor cards in `CAMERA` mode. |
| **Python Automated Tests** | **Verified** | `python -m pytest tests/vision tests/protocol tests/simulation tests/digital_twin -q` → **51 passed**. |
| **Digital Twin (`digital_twin/`)** | **Unit-tested** | `joint_mapper.py`, placeholder URDF checks, and `/twin/` Three.js feed verified; ROS 2 / `rviz2` not installed on this Windows machine. |

---

## 2. Repository Structure

```text
E:\HH 4.0\
├── firmware/                  ESP32-C6 non-blocking C++ firmware (PlatformIO + Arduino-ESP32 3.x)
│   ├── platformio.ini         espressif32@^8.0.0, esp32-c6-devkitm-1, USB CDC + CORE_DEBUG_LEVEL=0
│   ├── lib/ArduinoJson/       Vendored ArduinoJson 7.4.2
│   └── src/
│       ├── hardware_config.h  Authoritative GPIOs, shunt bank math, ADC/PWM constants, static_asserts
│       ├── config/finger_1..5.h  Per-finger config (all travel limits 0.0f..180.0f, placeholder currents/open/closed)
│       ├── finger_config.*    Config table + compile/runtime validator
│       ├── hal.h, hal_esp32.* ESP32 LEDC PWM, eFuse ADC_6db + pull-down, HWCDC USB + TCP transport
│       ├── MotionPlanner.*    Linear, Trapezoid, S-Curve open-loop trajectory profiles
│       ├── ServoManager.*     14-bit 50 Hz PWM attach/detach & 500..2500 us pulse mapping
│       ├── CurrentMonitor.*   ADC -> shunt V -> A, EMA/median/MA filters, contact/load & overcurrent latch
│       ├── Calibration.*      Range/validity checks + open/closed fraction conversion
│       ├── FingerController.* Per-finger motion/servo/current/fault coordinator
│       ├── SafetyManager.*    E-stop latch, 750 ms camera watchdog, hold/stop loss behavior
│       ├── ControlArbiter.*   Mode/source rules and priority enforcement
│       ├── GestureLibrary.*   6 built-in gestures + up to 8 RAM custom poses (14 max)
│       ├── HandController.*   5-finger state machine and protocol dispatcher
│       ├── Communication.*    Newline-delimited JSON parser/responder/telemetry emitter
│       └── main.cpp           Non-blocking 100 Hz control + telemetry + GPIO23 status LED
├── vision/                    Python 3D CV hand tracker
│   ├── config.yaml            Camera (`source: pc`, `only_in_camera_mode: true`), thresholds, mapping, transport
│   ├── hand_tracker.py        MediaPipe 21-landmark 3D/2D extractor, OpenCVHandDetector fallback, PC cam selector, pointing overlay
│   ├── finger_angle.py        Local 3D wrist frame (WristFrame), invariant tilt check, 3D bend + thumb opposition, synthetic_hand_3d
│   ├── calibration.py         Two-step visual open/closed range calibration (`vision/calibration.json`)
│   ├── motion_mapper.py       Finger mapping, inversion, EMA smoothing, deadband, slew rate, hold/stop timeout & recovery
│   ├── communication.py       Non-blocking BackendLink/SerialLink/TcpLink + single-slot JPEG preview relay
│   └── main.py                VisionApp loop, mode-gating, OpenCV window, native-resolution preview stream
├── dashboard/
│   ├── backend/
│   │   ├── main.py            FastAPI server, /ws/dashboard, /ws/vision, /ws/twin, REST & /api/vision/*
│   │   ├── device.py          Single owner of serial/TCP/simulator connection + immediate mode cache update
│   │   ├── sim_hand.py        Protocol-compatible deterministic software simulator (`simulated: true`)
│   │   └── persistence.py     JSONL session logger (`data/logs/`), saved poses (`data/poses.json`), health flags
│   └── frontend/              100% dependency-free HTML/CSS/JS workbench UI (`?v=13`)
├── digital_twin/              ROS 2 modular_hand_bridge, joint_mapping.yaml, placeholder URDF, Three.js /twin/
├── shared/                    finger_config.yaml, builtin_gestures.yaml, protocol.md
├── docs/                      architecture.md, calibration.md, hardware_mapping.md, troubleshooting.md
├── scripts/                   run_backend.sh, run_vision.sh, run_tests.sh
└── tests/                     firmware/, protocol/, simulation/, vision/, digital_twin/
```

---

## 3. Hardware Architecture & Bring-Up Notes (`GD002-Glyph-C6`)

All board pinout and electrical constants are centralized in [`firmware/src/hardware_config.h`](firmware/src/hardware_config.h) with compile-time `static_assert` duplicate-pin checks:

- **MCU:** Espressif `ESP32-C6-MINI-1-N4` (`4 MB` Flash, `160 MHz`).
- **Actuators (`Servo_1..5`):** GPIOs `9, 15, 16, 0, 7` — `50 Hz`, `14-bit` LEDC (`1.22 µs/tick`), `500–2500 µs` mapped across `0.0° – 180.0°`.
- **Current Sense (`CS_1..5`):** GPIOs `3, 4, 5, 2, 1` (`ADC1` channels `3, 4, 5, 2, 1`).
  - Low-side shunt bank per servo: `1 Ω || 2.2 Ω || 4.7 Ω || 10 Ω = 0.565831 Ω`, tapped through a `1 kΩ` series resistor (no op-amp).
  - Conservative thresholds (placeholders until bench-measured): `0.70 A` (Thumb/Index/Middle), `0.65 A` (Ring), `0.60 A` (Little).
- **Digital Inputs (`I1..I5`):** GPIOs `8, 6, 17, 18, 14` — active-low with external `4.7 kΩ` pull-ups + firmware `INPUT_PULLUP`.
- **External LED:** `GPIO23` (`MI` net on schematic). `GPIO14` is `I5` on this PCB and is **not** driven as an LED.
- **No I2C & No UART0:** `GPIO4/5` are `CS_2/3` (`kI2cAvailable = false`); `GPIO16/17` are `Servo_3/I3`. Serial control uses native **USB CDC (`HWCDC`)** (`ARDUINO_USB_CDC_ON_BOOT=1`, `ARDUINO_USB_MODE=1`).

### Key Hardware Bring-Up Fixes Applied
1. **ADC Noise & Floating Open Channels (`hal_esp32.cpp` `Esp32AdcInput`):**
   - Configured `analogSetAttenuation(ADC_6db)` globally *before* calling `analogReadMilliVolts()` + `analogSetPinAttenuation(pin, ADC_6db)` so curve-fitting eFuse calibration matches `kAdcFullScaleVolts = 1.9f`.
   - Enabled weak internal pull-down (`gpio_pulldown_en`) on `CS_1..5` without calling `pinMode(INPUT)` (which detaches ADC oneshot in Arduino-ESP32 3.x), preventing unconnected/bare-board ADC pins from floating into spurious overcurrent faults (~`2%` divider attenuation vs `1 kΩ` tap).
   - Averaged 4 `analogReadMilliVolts()` reads scaled to `0..4095`.
2. **USB CDC Telemetry Framing (`hal_esp32.cpp` `BridgeTransport` + `platformio.ini`):**
   - Configured `Serial.setRxBufferSize(2048)`, `Serial.setTxBufferSize(16384)`, `Serial.setTxTimeoutMs(10)`, and atomic line writes (`availableForWrite() >= len + 1`) so ~`5 KB` telemetry lines never truncate or stall USB CDC.
   - Set `-DCORE_DEBUG_LEVEL=0` and suppressed pre-boot prints so the serial port emits clean JSON lines immediately from boot.
3. **Full Servo Range (`firmware/src/config/finger_1..5.h` & `shared/finger_config.yaml`):**
   - Maximized all five `min_angle` / `max_angle` bounds from the narrow placeholder sub-ranges (`10..170` / `15..165` / `20..165`) to **`0.0° – 180.0°`** across both firmware C++ headers and `shared/finger_config.yaml` (`open_angle` / `closed_angle` calibration defaults remain distinct inside `[20°, 160°]`).
   - Verified Servo 1 (`GPIO9`) responding to `0.0°` and telemetry reporting `min_angle=0, max_angle=180` across all 5 channels on `COM8`.

---

## 4. Safety & Control Core (`firmware/src/`)

- **Boot State:** `SAFE` — all 5 fingers disabled (`enabled=false`, `relaxed=true`), PWM outputs detached until an operator switches modes and sends `ENABLE`.
- **Open-Loop Disclaimer:** `position_feedback_available: false`, `position_feedback_source: "none"`, per-finger `position_feedback: "open_loop_trajectory"`. `commanded_position` and `estimated_position` report the trajectory planner reference.
- **No Power Switch:** `DISABLE` and `RELAX` stop PWM pulses only; servo `5 V` bus remains hardware-powered.
- **Priority Arbitration (`ControlArbiter`):** `EMERGENCY_STOP` > hardware overcurrent faults > `manual` > `camera` > `gesture`. Only the active mode's source can move fingers; camera commands never switch modes.
- **Overcurrent Protection:** Latches `fault=true` only on the overloaded finger, stops trajectory and holds output attached without ever raising effort; remaining fingers stay controllable.
- **Camera Watchdog (`SafetyManager` + `HandController::setMode`):** `750 ms` without an accepted camera command triggers `hold` or `stop` (`SET_SAFE_BEHAVIOR`). Switching modes via `setMode()` clears `camera_link_lost_` unconditionally so leaving `CAMERA` mode clears stale watchdog banners.
- **Calibration Persistence:** Firmware calibration values live in RAM only (not written to NVS); re-apply or extend with NVS `Preferences` if power-cycle persistence is needed.

---

## 5. Computer Vision Pipeline (`vision/`)

Designed to work with **either MediaPipe Hand Landmarker** (`hand_landmarker.task`) or the pure-OpenCV **`OpenCVHandDetector`** skin/contour fallback:

1. **Camera Selection & Mode Gating (`hand_tracker.py`, `main.py`, `config.yaml`):**
   - `camera.source: pc` uses `select_pc_camera()` (`list_windows_camera_devices` + `score_camera_device`) to prefer the built-in PC webcam (`USB2.0 HD UVC WebCam` / `Integrated`) over external/virtual cameras, reusing the opened DirectShow capture (`return_capture=True`) to avoid double open/close races and auto-reopening after `20` consecutive read failures.
   - `camera.only_in_camera_mode: true` keeps the physical webcam **CLOSED (LED OFF)** and the OpenCV preview window closed during `SAFE`, `MANUAL`, `GESTURE`, `CALIBRATION`, and `DIGITAL_TWIN`. The webcam opens automatically when controller mode switches to `CAMERA` (pass `--always-on` to override; standalone `--source synthetic` without a backend runs immediately for CI/tests).
2. **21-Index 3D Finger & Wrist Geometry (`finger_angle.py`):**
   - Extracts `hand_world_landmarks` (metric 3D, preferred) and normalized `hand_landmarks` (for HUD overlay) across landmarks `0` (wrist), `1–4` (thumb), `5–8` (index), `9–12` (middle), `13–16` (ring), `17–20` (little).
   - `compute_wrist_frame()` builds an orthonormal palm frame (`Y: 0→9`, `X: 5→17` handedness-adjusted, `Z = X × Y`) with pitch/roll/yaw, `palm_scale`, and sign-invariant palm tilt check `tilt_deg = acos(|Z.z|)` (avoiding false `edge_on_tilt` dropouts around `140–180°` yaw/pitch when `Z` flips sign).
   - `calculate_joint_angles()` computes weighted 3D MCP/PIP/DIP bend + palm-plane thumb opposition (`thumb_opposition_weight: 0.30`).
3. **Motion Mapping & Shaping (`motion_mapper.py`, `calibration.py`):**
   - Normalizes raw flexions via `CalibrationParams` (`vision/calibration.json` or `config.yaml` defaults), maps `human_to_servo: [1..5]`, applies inversion, EMA smoothing (`0.35`), deadband (`0.02`), slew limit (`170°/s`), safe recovery (`2` frames), and `hold`/`stop` loss timeout (`0.35 s`).
4. **CV Overlay & GUI Stream (`hand_tracker.py`, `main.py`, `communication.py`):**
   - Draws the 21-point skeleton, wrist 3D axes at landmark `0`, per-finger flexion bars, wrist RPY, outer fingertip rings (`T, I, M, R, L`), and a green `POINTING` ray/reticle when index is extended (`< 0.35`) and middle/ring/little are curled (`> 0.45`).
   - Streams up-to-`640px` annotated JPEG frames (quality `72` at ~`15 Hz`) plus pose/tip/wrist metadata over `BackendLink.send_preview_frame()` via a single non-blocking slot separate from the servo command queue.

---

## 6. Dashboard Backend & Frontend (`dashboard/`)

### Backend (`dashboard/backend/`)
- **Single Link Owner (`device.py`):** Connects exclusively via `--mode serial --serial COM8 --baud 115200`, `--mode tcp`, or `--mode simulate` (`sim_hand.py`). Updates `latest_telemetry["mode"]` immediately upon `SET_MODE` / `EMERGENCY_STOP` acknowledgment.
- **WebSockets (`main.py`):**
  - `/ws/dashboard`: Browser control commands, `hello`, `telemetry` (with advisory health flags), `event`, `device_status`.
  - `/ws/vision`: Forced `source=camera`; accepts only `SET_POSITIONS`, `STOP`, `EMERGENCY_STOP`, `PING` (returns `mode` on `pong`) plus `vision_frame` JPEGs (`MAX_VISION_WS_BYTES = 262144`) accepted strictly when controller mode is `CAMERA`.
  - `/ws/twin`: Read-only telemetry broadcast.
- **REST Endpoints:**
  - `/api/health`, `/api/config`, `/api/telemetry`, `POST /api/command`, `GET/POST /api/poses`, `DELETE /api/poses/{name}`, `/api/twin/mapping`, `/docs`.
  - Mode-gated CV endpoints: `/api/vision/status`, `/api/vision/frame`, `/api/vision/stream` (return `STANDBY` / HTTP `204` outside `CAMERA` mode; cleared automatically by `broadcaster` whenever mode leaves `CAMERA`).

### Frontend (`dashboard/frontend/`, `?v=13`)
- **Zero-dependency Workbench UI:** Plain light palette (`#f2f4f6` background, `#ffffff` surfaces, `1px solid #d0d7de` `4px` radius, `#0b5cab` primary, `#b42318` E-STOP/fault, `#b45309` / `#fef3c7` contact/warn, `#15803d` / `#dcfce7` nominal), `tabular-nums` monospace on all angles, currents, limits, and timestamps.
- **Responsive Zero-Scroll Desktop (`>= 1081px`):** Fits top bar, command strip, all 5 finger cards (`CMD`, `EST`, `LIMITS`, sliders, jog controls, current sparkline + overcurrent dashed limit line, contact/fault/cal pills), and bottom drawer within `100vh` at `1280x720`, `1366x768`, and `1440x900` (`<= 1080px` falls back to normal scrolling).
- **Mode-Exclusive Camera View:** `#btn-camera-view`, `#tab-btn-camera`, and `#drawer-panel-camera` are completely hidden outside `CAMERA` mode. Switching to `CAMERA` reveals and opens **Camera View**, adding `.workbench.camera-expanded` to compact manual controls on the 5 motor cards (keeping telemetry, sparklines, and status/fault pills visible) so the CV video stage + 5 fingertip cards occupy most of the viewport.

---

## 7. Digital Twin (`digital_twin/`)

- **Joint Formula (`joint_mapping.yaml` & `modular_hand_bridge/joint_mapper.py`):**  
  `joint_angle_rad = direction * (servo_angle_deg - zero_offset_deg) * (pi / 180) + offset_rad`, clamped to `[lower_rad, upper_rad]` when `clamp_to_limits: true`.
- **Two Paths:** ROS 2 package (`digital_twin/ros2_bridge/`, `robot_state_publisher` + `/joint_states` + RViz2 using `modular_hand.urdf`) and `/twin/` Three.js browser viewer (vendored Three.js `0.160.0` using `/ws/twin`).

---

## 8. Running & Verification Summary

### Standard Commands
```bash
# Build & flash ESP32-C6 firmware
python -m platformio run -d firmware -t upload --upload-port COM8

# Start backend on COM8 hardware (or --mode simulate for software sim)
python dashboard/backend/main.py --mode serial --serial COM8 --baud 115200

# Start CV hand tracker (camera sleeps until dashboard enters CAMERA mode)
python -u vision/main.py --start-tracking

# Run all tests
bash scripts/run_tests.sh
```

### Latest Verified Results
- `tests/firmware/run_firmware_tests.sh`: **12,801 / 12,801 checks passed** (`-std=c++17 -Wall -Wextra -Werror`).
- `python -m pytest tests/vision tests/protocol tests/simulation tests/digital_twin -q`: **51 passed** (includes 21-landmark 3D wrist frame & tilt-occlusion tests, camera-mode gating tests, `0–180°` limit tests, protocol/backend/simulator/twin tests).
- `python -m platformio run -d firmware -t upload --upload-port COM8`: **`[SUCCESS]`** (`RAM: 19.3%`, `Flash: 79.7%`).
- Live integration checks: Verified `SAFE` / `MANUAL` (`camera=OFF`, `/api/vision/frame` HTTP `204`) ↔ `CAMERA` (`USB2.0 HD UVC WebCam` + MediaPipe active, `200 image/jpeg`, continuous `occ=False` even at `+147°` pitch) ↔ `SAFE` (`camera=OFF` immediately), and confirmed `COM8` telemetry reports `(min_angle=0, max_angle=180)` for all 5 fingers.

---

## 9. Remaining Bench / Future Owner Tasks

1. **Bench Mechanical & Electrical Calibration:**
   - Now that travel limits span the full `0°–180°`, physically verify tendon/linkage mechanical stops on Fingers `1..5` (starting carefully before commanding `0°` or `180°` extremes) and record calibrated `open_angle`, `closed_angle`, idle current baselines, and contact/overcurrent thresholds into `firmware/src/config/finger_1..5.h` and `shared/finger_config.yaml`.
   - Measure 5 V servo supply droop and `0.5658 Ω` shunt temperature rise under loaded stall conditions on all 5 channels.
2. **Real URDF & ROS 2 Launch:**
   - Export/create the measured CAD URDF in `digital_twin/robot_description/urdf/`, update `digital_twin/joint_mapping.yaml` (`placeholder: false`), and build/launch `colcon build --packages-select modular_hand_bridge` + `ros2 launch modular_hand_bridge twin.launch.py` on a ROS 2 system.
3. **Optional Visual Review & Git Sync:**
   - Visually inspect all desktop views (especially **Camera View** during `CAMERA` mode) in your browser at `http://127.0.0.1:8000/`.
   - Local changes made after commit `41063be` (HAL/ADC fixes, 21-point 3D + pointing CV, mode-exclusive Camera View, `0–180°` servo limits, and updated docs/tests) are uncommitted in the workspace — review with `git status` / `git diff` and commit/push when ready.
   - Add NVS persistence (`Preferences`) in firmware only if retaining runtime calibrations across power cycles is desired.

---

## 10. Critical Engineering Constraints (Do Not Regress)

- Never claim closed-loop position feedback or force in Newtons without calibrated force coefficients.
- Never increase servo PWM drive in response to overcurrent faults.
- Keep all GPIOs centralized in `firmware/src/hardware_config.h`; preserve static-assert pin checks (`GPIO14` is `I5`, `GPIO23` is external LED).
- Preserve all frontend JS class/ID/`data-role` bindings (`chip`, `badge`, `finger-card`, `contact-pill`, `mode-selector`, `summary-value`, etc.) and bump `?v=` cache-busting parameters whenever updating `dashboard/frontend/` assets.
