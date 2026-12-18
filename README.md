# Modular Five-Finger Robotic Hand Platform

End-to-end **ESP32-C6 firmware**, **3D computer-vision hand tracker**, **FastAPI control backend**, **industrial workbench browser UI**, **digital twin**, **simulator**, and **automated test suite** for a five-finger robotic hand (`Thumb`, `Index`, `Middle`, `Ring`, `Little`, servo IDs `1..5`).

**Repository:** `https://github.com/IZUMI-Xprime/HH4.0`  
**Controller board:** PCB Cupid Glyph C6 (`GD002-Glyph-C6` / `ESP32-C6-MINI-1-N4`)  
**Default servo limits:** `140.0° – 180.0°` for all five fingers (40° swing, open `180°`, closed `140°`; `500–2500 µs` @ 50 Hz, 14-bit LEDC PWM)

> **Open-loop architecture notice:** The servos have no position encoder.
> `commanded_position` / `estimated_position` represent the firmware's
> open-loop trajectory generator output, not measured joint angles. Current
> monitoring (`CS_1..5`) estimates contact/load only; `estimated_force_n` stays
> `null` unless calibrated externally.

---

## Current Project Status

- **Hardware verified (`COM8`, `simulated: false`):** Compiled, flashed via PlatformIO (`esptool`), and verified live serial telemetry, `HWCDC` USB communication, `ADC_6db` eFuse current-sense reads (`analogReadMilliVolts`), mode arbitration, `140°–180°` travel limits (40° swing, open `180°`, closed `140°`) across all 5 channels, active-LOW `I1..I5` limit switches + `auto`/`manual` finger selection, and live **Servo 1** actuation (`0.0°`).
- **Vision verified (live PC webcam + auto-managed):** Real built-in webcam (`USB2.0 HD UVC WebCam`) running **MediaPipe Hand Landmarker** 21-point 3D hand + wrist tracking, fingertip (`T, I, M, R, L`) & `POINTING` ray overlay, mode-gated capture (`CAMERA` mode only, auto-launched & watchdog-managed by backend unless `--no-vision` is passed), and OpenCV contour fallback (`OpenCVHandDetector`).
- **Dashboard workbench (`?v=15`) & live link switching:** Plain light laboratory UI (`#f2f4f6` / `#ffffff`, `tabular-nums` monospace telemetry), stationary top **Connection** bar to switch live between **Simulate**, **Serial** (COM scan + baud), and **Wi-Fi** (`IP` + TCP port) without restarting the server, desktop zero-scroll `100vh` fit (`>= 1081px`), live sparklines, `Avoiding` collision badges, and an auto-expanding **Camera View** exclusive to `CAMERA` mode.
- **Digital Twin CAD URDF & 3D collision avoidance:** Imported CAD URDF (`digital_twin/robot_description/imported/active.urdf`, sourced from `hand_urdf.urdf` with `21` links, `21` binary `.stl` meshes, `15` coupled movable joints in `index, thumb, middle, ring, little` order), live `/twin/` Three.js viewer + URDF/mesh importer (`digital_twin/urdf_importer.py`), and real-time 3D cooperative finger collision avoidance (`digital_twin/collision.py`, `1.5 mm` minimum surface clearance). The joint mapping uses zero offset `180°` and scaled directions, so the 40° servo swing (`140°–180°`) covers the full finger bend.
- **Known board issue:** On the current Glyph C6 board, `GPIO6` (`D6`) is shorted to `GPIO7` (`D7`). This makes the Ring finger (`S4`) presence switch read as always attached. Fix the solder bridge between `D6` and `D7`.
- **Automated tests:** `12,837 / 12,837` firmware C++ host checks passed (`tests/firmware/run_firmware_tests.sh`) and `59 passed` across `tests/vision`, `tests/protocol`, `tests/simulation`, and `tests/digital_twin`.
- **Remaining bench/field tasks:** Full multi-finger mechanical open/closed angle & idle-current bench calibration on fingers `2..5`, 5 V servo power supply thermal/load test, and running the ROS 2 `modular_hand_bridge` launch on a ROS 2 machine.

---

## Repository Layout

```text
firmware/            ESP32-C6 non-blocking C++ firmware (PlatformIO, Arduino-ESP32 3.x)
  src/config/        Per-finger constants (finger_1.h .. finger_5.h)
vision/              21-landmark 3D OpenCV + MediaPipe hand tracker -> /ws/vision
dashboard/
  backend/           FastAPI server, Serial/TCP/Simulator link owner, REST + WS + session logs
  frontend/          Dependency-free HTML/CSS/JS workbench UI + Camera View
digital_twin/        ROS 2 bridge, CAD/imported URDF (`hand_urdf/`, `imported/`), `urdf_importer.py`, `collision.py`, `/twin/`
shared/              Authoritative YAML finger config, builtin_gestures.yaml, protocol.md
docs/                Hardware mapping, architecture, calibration, troubleshooting
scripts/             Bash launch/test helpers (run_backend.sh, run_vision.sh, run_tests.sh)
tests/               firmware (C++), simulation, protocol, vision, digital_twin test suites
```

---

## Quick Start

### 1. Install Python dependencies

Requirements: Python 3.10+ (Node.js is not required for the frontend).

```bash
python -m pip install -r dashboard/backend/requirements.txt
python -m pip install -r vision/requirements.txt
```

### 2. Run with Real Hardware (ESP32-C6 + PC Webcam)

```bash
# Optional: build & flash firmware to ESP32-C6 on COM8 (use your board's COM port)
python -m platformio run -d firmware -t upload --upload-port COM8

# Start dashboard backend (defaults to simulate; use Connection bar in UI to switch to Serial or Wi-Fi)
# Also auto-launches the laptop webcam tracker (pass --no-vision to launch vision manually)
python dashboard/backend/main.py --mode simulate

# Or start directly connected to ESP32-C6 over USB CDC serial or Wi-Fi TCP:
python dashboard/backend/main.py --mode serial --serial COM8 --baud 115200
python dashboard/backend/main.py --mode tcp --tcp-host 192.168.4.50 --tcp-port 8765

# Optional: run CV hand tracker standalone (--no-vision on backend if launching separately)
python -u vision/main.py --start-tracking
```

Open **`http://127.0.0.1:8000/`** (and **`http://127.0.0.1:8000/twin/`** for the 3D twin):
1. Use the top **Connection** bar to choose **Simulate**, **Serial** (`Port` scan + baud), or **Wi-Fi** (`Wi-Fi IP` + TCP `Port`) at runtime.
2. Controller boots safely in **`SAFE`** mode (no PWM until enabled).
3. Click **Manual** (or **Camera**), then click **Enable** to attach servo outputs.
4. In **Camera** mode, the built-in PC webcam powers ON automatically, the dashboard **Camera View** expands cleanly with fingertip + `POINTING` overlays, and switching away from **Camera** immediately turns the webcam and Camera View OFF.

### 3. Run Simulation / Synthetic Tests (No Hardware Needed)

```bash
# Simulator backend (telemetry clearly marked simulated: true)
python dashboard/backend/main.py --mode simulate --no-vision

# Optional: synthetic 21-landmark 3D hand smoke test
python vision/main.py --source synthetic --start-tracking --no-display --max-frames 150
```

Helper scripts:
- `bash scripts/run_backend.sh` — starts simulation backend on `127.0.0.1:8000`
- `bash scripts/run_vision.sh --start-tracking` — starts standalone vision pipeline
- `bash scripts/run_tests.sh` — runs all 4 pytest suites + C++ firmware host harness

---

## Key Hardware & Architecture Facts

| Subsystem | Details |
|---|---|
| **MCU & USB** | `ESP32-C6-MINI-1-N4` (`4 MB` flash, `160 MHz`), `ARDUINO_USB_CDC_ON_BOOT=1`, `CORE_DEBUG_LEVEL=0`, atomic non-blocking `HWCDC` (`16 KB` TX / `2 KB` RX) |
| **Servo PWM (`Servo_1..5`)** | GPIOs `9, 15, 16, 0, 7` — `50 Hz`, `14-bit` LEDC, `500–2500 µs`, safe travel limits `140.0°–180.0°` (40° swing, open `180°`, closed `140°`) |
| **Current Sense (`CS_1..5`)** | GPIOs `3, 4, 5, 2, 1` (`ADC1`) — low-side shunt bank `1 || 2.2 || 4.7 || 10 Ω = 0.5658 Ω`, `1 kΩ` series tap, `ADC_6db` eFuse `analogReadMilliVolts` (`1.9 V` FS) + weak internal pull-down so open channels read ~`0.00 A` |
| **Inputs & LED** | Active-low `I1..I5` on GPIOs `8, 6, 17, 18, 14` (`4.7 kΩ` pull-ups); external status LED on `GPIO23` (`GPIO14` is `I5`, not LED) |
| **Pin Constraints** | No I2C (`GPIO4/5` are `CS_2/3`); no UART0 (`GPIO16/17` are `Servo_3/I3`); centralized in `firmware/src/hardware_config.h` with compile-time `static_assert` |
| **Safety & Priority** | `E-STOP` > hardware overcurrent fault (per-finger isolation, holds attached without raising effort) > `manual` > `camera` > `gesture`; `750 ms` firmware camera watchdog (`hold` or `stop`) |
| **Computer Vision** | 21-point 3D landmarks (`hand_world_landmarks`), palm-frame pitch/roll/yaw & invariant `acos(\|Z.z\|)` tilt check, `OpenCVHandDetector` fallback, fingertip & `POINTING` overlay, `only_in_camera_mode: true` |
| **Dashboard API** | `/ws/dashboard`, `/ws/vision` (`source=camera`, preview relay + `PING` keepalive), `/ws/twin` (read-only), `/api/device`, `/api/device/connect`, `/api/telemetry`, `/api/command`, `/api/poses`, `/api/vision/*`, `/api/twin/*`, `/twin/` |
| **Digital Twin** | CAD URDF (`hand_urdf.urdf` / `imported/active.urdf`, `21` STL meshes, `index, thumb, middle, ring, little` chain order), joint mapping with zero offset `180°` for the 40° servo swing, capsule-based 3D cooperative collision avoidance (`1.5 mm` clearance), browser URDF importer |

---

## Automated Tests

```bash
# Python suites (59 tests)
python -m pytest tests/vision tests/protocol tests/simulation tests/digital_twin -q

# Host C++ firmware harness (12,837 assertions)
bash tests/firmware/run_firmware_tests.sh
```

---

## Documentation Index

- **[HANDOVER.md](HANDOVER.md)** — Full engineering handover covering design decisions, hardware bring-up fixes, module internals, APIs, tests, and remaining bench tasks
- **[shared/protocol.md](shared/protocol.md)** — Newline JSON command/telemetry/event protocol, WebSockets & REST API
- **[docs/hardware_mapping.md](docs/hardware_mapping.md)** — Schematic pin map, shunt math, ADC scaling, placeholder defaults
- **[docs/architecture.md](docs/architecture.md)** — System architecture & component boundaries
- **[docs/calibration.md](docs/calibration.md)** — Servo range, current baseline, force, vision, and twin calibration
- **[docs/troubleshooting.md](docs/troubleshooting.md)** — Common serial, camera, ADC, and test issues
- Component guides: [firmware/README.md](firmware/README.md), [vision/README.md](vision/README.md), [dashboard/README.md](dashboard/README.md), [digital_twin/README.md](digital_twin/README.md), [tests/README.md](tests/README.md)
