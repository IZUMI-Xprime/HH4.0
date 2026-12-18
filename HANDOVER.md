# Engineering Handover — Modular Five-Finger Robotic Hand Platform

**Project:** Modular Five-Finger Robotic Hand Platform (`HH 4.0`)  
**Repository Root:** `E:\HH 4.0` (`origin`: `https://github.com/IZUMI-Xprime/HH4.0.git`)  
**Date:** December 18, 2026  
**Controller Target:** PCB Cupid Glyph C6 (`GD002-Glyph-C6` / `ESP32-C6-MINI-1-N4`, verified live on `COM8`)  
**Recent Commits:** `0434576` (limit switches, URDF importer, CV mapping), `8f31cea` (CAD URDF, cooperative 3D collision avoidance, laptop webcam auto-tracking, dashboard Serial/Wi-Fi link switching), `af489c2` (finger limits 140°–180° and 40° URDF swing mapping), `9e1d97c` (HANDOVER/README update)

This document captures the full architecture, hardware bring-up, firmware, 3D vision pipeline, FastAPI backend, workbench UI, digital twin, tests, and remaining physical-bench items for handing over the project.

---

## 1. Current Operational Status

| Area | Status | Notes |
|---|---|---|
| **Firmware (`firmware/`)** | **Verified on Hardware** | Built cleanly with PlatformIO (`RAM: 19.3%`, `Flash: 79.7%`), flashed to ESP32-C6 on `COM8`, tested with real Servo 1 (`0.0°` actuation), `140.0° – 180.0°` travel limits (40° swing, open `180°`, closed `140°`), active-LOW `I1..I5` limit switches, and `auto`/`manual` finger selection (`SET_FINGER_MODE`, `RESCAN_FINGERS`, `SET_FINGER_SELECTION`). |
| **Host Firmware C++ Suite** | **Verified** | `tests/firmware/run_firmware_tests.sh` compiled cleanly (`-std=c++17 -Wall -Wextra -Werror`) and passed **12,837 / 12,837 checks**. |
| **Computer Vision (`vision/`)** | **Verified on PC Webcam** | Auto-managed laptop webcam (`USB2.0 HD UVC WebCam` + MediaPipe 21-point 3D tracking + wrist frame), `OpenCVHandDetector` fallback, `CAMERA`-mode-only gating, periodic `PING` keepalives (`heartbeat_s`), and `vision_frame` freshness keepalive. |
| **Dashboard Backend & Simulator** | **Verified** | Runtime link switching (`DeviceManager.switch_connection`, `GET /api/device`, `POST /api/device/connect` for `simulate` / `serial` / `tcp` + COM scan), auto-managed vision subprocess (`--managed`), URDF import/reset APIs (`/api/twin/urdf`, `/api/twin/import`, `/api/twin/reset`), and simulator 3D collision avoidance. |
| **Dashboard Frontend** | **Verified in Browser** | Plain light laboratory workbench UI (`?v=15`), stationary top **Connection** bar (`Simulate` / `Serial` / `Wi-Fi` + IP & COM port), `Avoiding` finger badges, `LAPTOP CAM LIVE` badge, `ensureEnableMode()` CAMERA preservation, and auto-expanding **Camera View**. |
| **Python Automated Tests** | **Verified** | `python -m pytest tests/vision tests/protocol tests/simulation tests/digital_twin -q` → **59 passed**. |
| **Digital Twin (`digital_twin/`)** | **Verified in Browser + Unit Tests** | Active imported CAD hand URDF (`hand_urdf.urdf` / `imported/active.urdf`, `21` links, `21` binary `.stl` meshes, `15` movable joints mapped as `index, thumb, middle, ring, little`), `/twin/` Three.js mesh viewer + `AVOIDING (1.5 mm)` clearance HUD, `urdf_importer.py`, and `FingerCollisionAvoidance` (`collision.py`). ROS 2 / `rviz2` not installed on this Windows machine. |

---

## 2. Repository Structure

```text
E:\HH 4.0\
├── firmware/                  ESP32-C6 non-blocking C++ firmware (PlatformIO + Arduino-ESP32 3.x)
│   ├── platformio.ini         espressif32@^8.0.0, esp32-c6-devkitm-1, USB CDC + CORE_DEBUG_LEVEL=0
│   ├── lib/ArduinoJson/       Vendored ArduinoJson 7.4.2
│   └── src/
│       ├── hardware_config.h  Authoritative GPIOs, shunt bank math, ADC/PWM constants, static_asserts
│       ├── config/finger_1..5.h  Per-finger config (all travel limits 140.0f..180.0f, open 180.0f, closed 140.0f, placeholder currents)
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
│   │   ├── main.py            FastAPI server, /ws/*, /api/device*, /api/twin/*, /api/vision/*, managed vision
│   │   ├── device.py          Runtime serial/TCP/simulator link switcher (switch_connection, list_serial_ports)
│   │   ├── sim_hand.py        Protocol simulator (`simulated: true`), limit switches, 3D collision avoidance
│   │   └── persistence.py     JSONL session logger (`data/logs/`), saved poses (`data/poses.json`), health flags
│   └── frontend/              100% dependency-free HTML/CSS/JS workbench UI (`?v=15`, Connection bar + Camera View)
├── digital_twin/
│   ├── collision.py           3D capsule collision avoidance (`FingerCollisionAvoidance`, cooperative opening yield)
│   ├── urdf_importer.py       URDF + mesh bundle validator/importer, CLI (`--meshes`, `--reset`), auto-mapping
│   ├── imported_joint_mapping.yaml  Active mapping (`thumb`, `index`, `middle`, `ring`, `little`)
│   ├── robot_description/     Placeholder URDF + `hand_urdf/` (21-mesh CAD bundle) + `imported/` active bundle
│   ├── ros2_bridge/           ROS 2 `modular_hand_bridge` package (`/joint_states`)
│   └── visualization/         Vendored Three.js 0.160.0 `/twin/` viewer with live URDF upload & clearance HUD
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
3. **40° Servo Swing (`firmware/src/config/finger_1..5.h` & `shared/finger_config.yaml`):**
   - All five fingers use **`min_angle = 140.0°`, `max_angle = 180.0°`, `open_angle = 180.0°`, `closed_angle = 140.0°`** in both the firmware C++ headers and `shared/finger_config.yaml`. Each servo has a 40° swing, and a high angle is open.
   - The same defaults are in the FirmGen firmware (`E:\FIRMGEN\HH4.0\my_firmware`, `firmware/modules/hand_core.c`, repo `IZUMI-Xprime/HH-4.0-FirmGen`, branch `FG-my-work`).
   - Verified live telemetry on `COM8` reports `min_angle=140, max_angle=180, open_angle=180, closed_angle=140` for all 5 fingers.
4. **Known Board Issue (S4 / Ring):**
   - On the current Glyph C6 board, `GPIO6` (`D6`, `I2`) is shorted to `GPIO7` (`D7`, `Servo_5` output, held LOW at idle). This makes the Ring finger (`S4`) read as always attached. Fix the solder bridge between `D6` and `D7`.

---

## 4. Safety & Control Core (`firmware/src/`)

- **Boot State:** `SAFE` — all 5 fingers disabled (`enabled=false`, `relaxed=true`), PWM outputs detached until an operator switches modes and sends `ENABLE`.
- **Open-Loop Disclaimer:** `position_feedback_available: false`, `position_feedback_source: "none"`, per-finger `position_feedback: "open_loop_trajectory"`. `commanded_position` and `estimated_position` report the trajectory planner reference.
- **No Power Switch:** `DISABLE` and `RELAX` stop PWM pulses only; servo `5 V` bus remains hardware-powered.
- **Priority Arbitration (`ControlArbiter`):** `EMERGENCY_STOP` > hardware overcurrent faults > `manual` > `camera` > `gesture`. Only the active mode's source can move fingers; camera commands never switch modes.
- **Overcurrent Protection:** Latches `fault=true` only on the overloaded finger, stops trajectory and holds output attached without ever raising effort; remaining fingers stay controllable.
- **Camera Watchdog (`SafetyManager` + `HandController::setMode`):** `750 ms` without an accepted camera command (`SET_POSITIONS` or `PING` keepalive) triggers `hold` or `stop` (`SET_SAFE_BEHAVIOR`). Switching modes via `setMode()` clears `camera_link_lost_` unconditionally so leaving `CAMERA` mode clears stale watchdog banners.
- **Limit Switches & Finger Selection:** Active-LOW `I1..I5` switch edge gating (`limit_triggered`, `limit_direction`) halts motion into asserted switches while permitting reverse escape; `SET_FINGER_MODE` (`auto`/`manual`), `RESCAN_FINGERS`, and `SET_FINGER_SELECTION` control attached/visible finger outputs.
- **Simulator 3D Collision Avoidance (`sim_hand.py` + `digital_twin/collision.py`):** Enabled by default (`SET_COLLISION_AVOIDANCE`, `DEFAULT_MIN_CLEARANCE_M = 0.0015` m = `1.5 mm`), keeping fingers non-intersecting during multi-finger motion while cooperatively yielding curled blockers during `OPEN` moves so fingers disengage without deadlocking.
- **Calibration Persistence:** Firmware calibration values live in RAM only (not written to NVS); re-apply or extend with NVS `Preferences` if power-cycle persistence is needed.

---

## 5. Computer Vision Pipeline (`vision/`)

Designed to work with **either MediaPipe Hand Landmarker** (`hand_landmarker.task`) or the pure-OpenCV **`OpenCVHandDetector`** skin/contour fallback:

1. **Camera Selection & Mode Gating (`hand_tracker.py`, `main.py`, `config.yaml`):**
   - `camera.source: pc` uses `select_pc_camera()` (`list_windows_camera_devices` + `score_camera_device`) to prefer the built-in PC webcam (`USB2.0 HD UVC WebCam` / `Integrated`) over external/virtual cameras, reusing the opened DirectShow capture (`return_capture=True`) to avoid double open/close races and auto-reopening after `20` consecutive read failures.
   - `camera.only_in_camera_mode: true` keeps the physical webcam **CLOSED (LED OFF)** and the OpenCV preview window closed during `SAFE`, `MANUAL`, `GESTURE`, `CALIBRATION`, and `DIGITAL_TWIN`. When launched by `dashboard/backend/main.py` (`auto_vision` default unless `--no-vision`), `vision/main.py --source pc --start-tracking --managed --no-display` auto-starts cleanly, sends periodic `PING` keepalives (`heartbeat_s`) even when no hand is in frame so the `750 ms` watchdog never falsely trips, and automatically yields if an external non-managed vision client connects.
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
- **Runtime Link Manager (`device.py`):** Supports CLI boot modes (`--mode simulate`, `--mode serial --serial COM8 --baud 115200`, `--mode tcp --tcp-host ...`) **and live runtime switching** via `DeviceManager.switch_connection()` without restarting FastAPI. Also enumerates COM ports (`list_serial_ports()`), broadcasts `device_status` over `/ws/dashboard` and `/ws/twin`, and updates `latest_telemetry["mode"]` on mode/E-stop acks.
- **WebSockets (`main.py`):**
  - `/ws/dashboard`: Browser control commands, `hello`, `telemetry` (with advisory health flags), `event`, `device_status`.
  - `/ws/vision`: Forced `source=camera`; accepts `SET_POSITIONS`, `STOP`, `EMERGENCY_STOP`, `PING` (returns `mode` on `pong`, resets camera watchdog via `_camera_ok`), `vision_hello` (`managed` handoff), plus `vision_frame` JPEGs (`MAX_VISION_WS_BYTES = 262144`) accepted strictly in `CAMERA` mode.
  - `/ws/twin`: Read-only telemetry broadcast (rejects motion/control commands).
- **REST Endpoints:**
  - `/api/health`, `/api/config`, `/api/telemetry`, `/api/device`, `POST /api/device/connect`, `POST /api/command`, `GET/POST /api/poses`, `DELETE /api/poses/{name}`, `/docs`.
  - Twin endpoints: `/api/twin/mapping`, `/api/twin/urdf`, `POST /api/twin/import`, `POST /api/twin/reset` (also reloads `sim._collision_model`).
  - Mode-gated CV endpoints: `/api/vision/status`, `/api/vision/frame`, `/api/vision/stream` (return `STANDBY` / HTTP `204` outside `CAMERA` mode; cleared automatically by `broadcaster` whenever mode leaves `CAMERA`).

### Frontend (`dashboard/frontend/`, `?v=15`)
- **Zero-dependency Workbench UI:** Plain light palette (`#f2f4f6` background, `#ffffff` surfaces, `1px solid #d0d7de` `4px` radius, `#0b5cab` primary, `#b42318` E-STOP/fault, `#b45309` / `#fef3c7` contact/warn, `#15803d` / `#dcfce7` nominal), `tabular-nums` monospace on all angles, currents, limits, and timestamps.
- **Stationary Connection Bar (**.connection-strip**):** Anchored directly under `.topbar` (above dynamic `#banners` so link toggles never shift controls vertically); lets the operator switch between **Simulate**, **Serial** (`Port` datalist + `Scan` + `Baud`), and **Wi-Fi** (`Wi-Fi IP` + TCP `Port`) at runtime, displaying active link descriptions/errors live and hiding `SIMULATED: TRUE` when running on real hardware.
- **Responsive Zero-Scroll Desktop (`>= 1081px`):** Fits top bar, connection strip, command strip, all 5 finger cards (`CMD`, `EST`, `LIMITS`, sliders, jog controls, current sparkline + overcurrent dashed limit line, `Avoiding` / contact / fault / cal pills), and bottom drawer cleanly.
- **Mode-Exclusive Camera View & Controls:** `#btn-camera-view`, `#tab-btn-camera`, and `#drawer-panel-camera` are completely hidden outside `CAMERA` mode. Clicking **Enable** inside `CAMERA` mode uses `ensureEnableMode()` (preserves `CAMERA` mode), **Camera View** shows `LAPTOP CAM LIVE`, and switching away turns tracking OFF.

---

## 7. Digital Twin (`digital_twin/`)

- **Joint Formula (`joint_mapping.yaml` / `imported_joint_mapping.yaml` & `joint_mapper.py`):**  
  `joint_angle_rad = direction * (servo_angle_deg - zero_offset_deg) * (pi / 180) + offset_rad`, clamped to `[lower_rad, upper_rad]` when `clamp_to_limits: true`.
- **40° Swing Mapping:** All fingers use `zero_offset_deg: 180.0` and `offset_rad: 0.0`. Directions are scaled so servo `180°` gives `0 rad` (straight) and servo `140°` gives the full URDF flexion limit: MCP (`link21..25`) `+1.25`; PIP index `link31` `+1.125`, PIP `link32..35` `-1.125`; DIP `end_link1..5` `+2.25`. URDF joint limits are unchanged.
- **Active CAD URDF Model (`robot_description/hand_urdf/` & `imported/active.urdf`):**
  - Expanded CAD assembly into plain URDF (`21` links, `21` binary `.stl` meshes, `5` fixed base joints, `15` coupled movable joints) with verified physical order `index, thumb, middle, ring, little`:
    - `finger_id 1` (`thumb`): `link22`, `link32`, `end_link5`
    - `finger_id 2` (`index`): `link21`, `link31`, `end_link4`
    - `finger_id 3` (`middle`): `link23`, `link35`, `end_link1`
    - `finger_id 4` (`ring`): `link24`, `link34`, `end_link2`
    - `finger_id 5` (`little`): `link25`, `link33`, `end_link3`
- **Two Paths & URDF Importer:** ROS 2 package (`modular_hand_bridge`) + Three.js browser viewer (`/twin/`, vendored Three.js `0.160.0` using `/ws/twin`) supporting direct browser `.urdf` + mesh uploads (`urdf_importer.py`, CLI `--meshes` / `--reset`).
- **3D Cooperative Collision Avoidance (`digital_twin/collision.py`):**
  - `FingerCollisionAvoidance` extracts link surface capsules from STL/OBJ/primitive geometry and runs two-pass `resolve_step()` (`1.5 mm` minimum clearance): `Pass 1` clamps advancing collisions via `bisect_max_fraction`; `Pass 2` yields closed neighbor blockers slightly toward their open offsets (`zero_offset_deg`) whenever an opening finger needs room past a crossed finger arc (e.g., `Index` opening beneath curled `Thumb`), preventing interlock deadlocks while keeping `>= 1.5 mm` surface clearance. `/twin/` highlights avoiding joints and displays `AVOIDING (1.5 mm)` / `Min clearance`.

---

## 8. Running & Verification Summary

### Standard Commands
```bash
# Build & flash ESP32-C6 firmware
python -m platformio run -d firmware -t upload --upload-port COM8

# Start backend in simulation mode (also auto-manages laptop webcam; add --no-vision to disable)
# Or use the top Connection bar in the UI to switch live to Serial or Wi-Fi
python dashboard/backend/main.py --mode simulate

# Or start directly on COM8 / TCP Wi-Fi
python dashboard/backend/main.py --mode serial --serial COM8 --baud 115200
python dashboard/backend/main.py --mode tcp --tcp-host 192.168.4.50 --tcp-port 8765

# Run all tests
bash scripts/run_tests.sh
```

### Latest Verified Results
- `tests/firmware/run_firmware_tests.sh`: **12,837 / 12,837 checks passed** (`-std=c++17 -Wall -Wextra -Werror`).
- `python -m pytest tests/vision tests/protocol tests/simulation tests/digital_twin -q`: **59 passed** (covers runtime Serial/Wi-Fi/Simulate switching, active CAD URDF + `FingerCollisionAvoidance` cooperative disengagement, camera `PING` keepalive, limit switches/auto-manual finger selection, 21-landmark 3D wrist frame, and simulator safety rules).
- `python -m platformio run -d firmware -t upload --upload-port COM8`: **`[SUCCESS]`** (`RAM: 19.3%`, `Flash: 79.7%`).
- Live browser checks (`/` & `/twin/`):
  - Verified Thumb (`S1` → `link22/32/end_link5`) and Index (`S2` → `link21/31/end_link4`) 3D STL articulation, global `Close` (`1.50 mm` clearance, `AVOIDING (1.5 mm)`), conflict-free single-finger `Open` on Index, and `LAPTOP CAM LIVE` auto-tracking without `Camera link lost`.
  - Verified stationary Connection bar switching directly across `Simulate` → `Serial` (`COM5`) → `Wi-Fi` (`192.168.4.55:8765`) → `Simulate` with `0` console or HTTP `4xx`/`5xx` errors.

---

## 9. Remaining Bench / Future Owner Tasks

1. **Bench Mechanical & Electrical Calibration:**
   - Travel limits are `140°–180°` (40° swing). Physically verify tendon/linkage mechanical stops on Fingers `1..5` (starting carefully before commanding `140°` or `180°`) and record calibrated `open_angle`, `closed_angle`, idle current baselines, and contact/overcurrent thresholds into `firmware/src/config/finger_1..5.h` and `shared/finger_config.yaml`.
   - Fix the `D6`–`D7` solder bridge on the Glyph C6 board so the Ring finger (`S4`) presence switch reads correctly.
   - Measure 5 V servo supply droop and `0.5658 Ω` shunt temperature rise under loaded stall conditions on all 5 channels.
2. **Real Hardware Link Bring-Up & ROS 2 Launch:**
   - Flash/power the ESP32-C6 over USB serial (`COMx`) or Wi-Fi TCP and connect live from the dashboard **Connection** bar (verifying live telemetry, limit switches, and joint signs against the CAD `/twin/` model).
   - Build and run `colcon build --packages-select modular_hand_bridge` + `ros2 launch modular_hand_bridge twin.launch.py` on a ROS 2 machine using `digital_twin/robot_description/imported/active.urdf` + `digital_twin/imported_joint_mapping.yaml`.
   - Add NVS persistence (`Preferences`) in firmware only if retaining runtime calibrations across power cycles is desired.

---

## 10. Critical Engineering Constraints (Do Not Regress)

- Never claim closed-loop position feedback or force in Newtons without calibrated force coefficients.
- Never increase servo PWM drive in response to overcurrent faults.
- Keep all GPIOs centralized in `firmware/src/hardware_config.h`; preserve static-assert pin checks (`GPIO14` is `I5`, `GPIO23` is external LED).
- Preserve all frontend JS class/ID/`data-role` bindings (`chip`, `badge`, `finger-card`, `contact-pill`, `mode-selector`, `summary-value`, etc.) and bump `?v=` cache-busting parameters whenever updating `dashboard/frontend/` assets.
