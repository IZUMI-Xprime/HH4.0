# Modular Five-Finger Robotic Hand Platform

End-to-end **ESP32-C6 firmware**, **3D computer-vision hand tracker**, **FastAPI control backend**, **industrial workbench browser UI**, **digital twin**, **simulator**, and **automated test suite** for a five-finger robotic hand (`Thumb`, `Index`, `Middle`, `Ring`, `Little`, servo IDs `1..5`).

**Repository:** `https://github.com/IZUMI-Xprime/HH4.0`  
**Controller board:** PCB Cupid Glyph C6 (`GD002-Glyph-C6` / `ESP32-C6-MINI-1-N4`)  
**Default servo limits:** `0.0° – 180.0°` (`500–2500 µs` @ 50 Hz, 14-bit LEDC PWM)

> **Open-loop architecture notice:** The servos have no position encoder.
> `commanded_position` / `estimated_position` represent the firmware's
> open-loop trajectory generator output, not measured joint angles. Current
> monitoring (`CS_1..5`) estimates contact/load only; `estimated_force_n` stays
> `null` unless calibrated externally.

---

## Current Project Status

- **Hardware verified (`COM8`, `simulated: false`):** Compiled, flashed via PlatformIO (`esptool`), and verified live serial telemetry, `HWCDC` USB communication, `ADC_6db` eFuse current-sense reads (`analogReadMilliVolts`), mode arbitration, `0°–180°` travel limits across all 5 channels, and live **Servo 1** actuation (`0.0°`).
- **Vision verified (live PC webcam + synthetic):** Real built-in webcam (`USB2.0 HD UVC WebCam`) running **MediaPipe Hand Landmarker** 21-point 3D hand + wrist tracking, fingertip (`T, I, M, R, L`) & `POINTING` ray overlay, mode-gated capture (`CAMERA` mode only), and OpenCV contour fallback (`OpenCVHandDetector`).
- **Dashboard workbench verified:** Plain light laboratory UI (`#f2f4f6` / `#ffffff`, `tabular-nums` monospace telemetry), desktop zero-scroll `100vh` fit (`>= 1081px`), live sparklines, calibration/pose/gesture tools, and an auto-expanding **Camera View** visible exclusively in `CAMERA` mode.
- **Automated tests:** `12,801 / 12,801` firmware C++ host checks passed (`tests/firmware/run_firmware_tests.sh`) and `51 passed` across `tests/vision`, `tests/protocol`, `tests/simulation`, and `tests/digital_twin`.
- **Remaining bench/field tasks:** Full multi-finger mechanical open/closed angle & idle-current bench calibration on fingers `2..5`, 5 V servo power supply thermal/load test, replacing the placeholder URDF with the CAD URDF, and running the ROS 2 `modular_hand_bridge` launch on a ROS 2 machine.

---

## Repository Layout

```text
firmware/            ESP32-C6 non-blocking C++ firmware (PlatformIO, Arduino-ESP32 3.x)
  src/config/        Per-finger constants (finger_1.h .. finger_5.h)
vision/              21-landmark 3D OpenCV + MediaPipe hand tracker -> /ws/vision
dashboard/
  backend/           FastAPI server, Serial/TCP/Simulator link owner, REST + WS + session logs
  frontend/          Dependency-free HTML/CSS/JS workbench UI + Camera View
digital_twin/        ROS 2 bridge (modular_hand_bridge), joint_mapping.yaml, URDF, Three.js /twin/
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

# Terminal 1: Start dashboard backend connected over USB CDC serial
python dashboard/backend/main.py --mode serial --serial COM8 --baud 115200

# Terminal 2: Start 3D CV hand tracker (camera stays OFF until you select CAMERA mode)
python -u vision/main.py --start-tracking
```

Open **`http://127.0.0.1:8000/`**:
1. Controller boots safely in **`SAFE`** mode (no PWM until enabled).
2. Click **Manual** (or **Camera**), then click **Enable** to attach servo outputs.
3. In **Camera** mode, the built-in PC webcam powers ON, the OpenCV preview and dashboard **Camera View** expand cleanly with fingertip + `POINTING` overlays, and switching away from **Camera** immediately turns the webcam and Camera View OFF.

### 3. Run in Simulation Mode (No Hardware Needed)

```bash
# Terminal 1: Simulator backend (telemetry clearly marked simulated: true)
python dashboard/backend/main.py --mode simulate

# Optional Terminal 2: Synthetic 21-landmark 3D hand smoke test
python vision/main.py --source synthetic --start-tracking --no-display --max-frames 150
```

Helper scripts:
- `bash scripts/run_backend.sh` — starts simulation backend on `127.0.0.1:8000`
- `bash scripts/run_vision.sh --start-tracking` — starts vision pipeline
- `bash scripts/run_tests.sh` — runs all 4 pytest suites + C++ firmware host harness

Wi-Fi TCP mode (if `firmware/src/secrets.h` configures Wi-Fi):
```bash
python dashboard/backend/main.py --mode tcp --tcp-host 192.168.4.50 --tcp-port 8765
```

---

## Key Hardware & Architecture Facts

| Subsystem | Details |
|---|---|
| **MCU & USB** | `ESP32-C6-MINI-1-N4` (`4 MB` flash, `160 MHz`), `ARDUINO_USB_CDC_ON_BOOT=1`, `CORE_DEBUG_LEVEL=0`, atomic non-blocking `HWCDC` (`16 KB` TX / `2 KB` RX) |
| **Servo PWM (`Servo_1..5`)** | GPIOs `9, 15, 16, 0, 7` — `50 Hz`, `14-bit` LEDC, `500–2500 µs`, safe travel limits `0.0°–180.0°` |
| **Current Sense (`CS_1..5`)** | GPIOs `3, 4, 5, 2, 1` (`ADC1`) — low-side shunt bank `1 || 2.2 || 4.7 || 10 Ω = 0.5658 Ω`, `1 kΩ` series tap, `ADC_6db` eFuse `analogReadMilliVolts` (`1.9 V` FS) + weak internal pull-down so open channels read ~`0.00 A` |
| **Inputs & LED** | Active-low `I1..I5` on GPIOs `8, 6, 17, 18, 14` (`4.7 kΩ` pull-ups); external status LED on `GPIO23` (`GPIO14` is `I5`, not LED) |
| **Pin Constraints** | No I2C (`GPIO4/5` are `CS_2/3`); no UART0 (`GPIO16/17` are `Servo_3/I3`); centralized in `firmware/src/hardware_config.h` with compile-time `static_assert` |
| **Safety & Priority** | `E-STOP` > hardware overcurrent fault (per-finger isolation, holds attached without raising effort) > `manual` > `camera` > `gesture`; `750 ms` firmware camera watchdog (`hold` or `stop`) |
| **Computer Vision** | 21-point 3D landmarks (`hand_world_landmarks`), palm-frame pitch/roll/yaw & invariant `acos(\|Z.z\|)` tilt check, `OpenCVHandDetector` fallback, fingertip & `POINTING` overlay, `only_in_camera_mode: true` |
| **Dashboard API** | `/ws/dashboard`, `/ws/vision` (`source=camera` enforced, preview JPEG relay), `/ws/twin` (read-only), `/api/telemetry`, `/api/command`, `/api/poses`, `/api/vision/status`, `/api/vision/frame`, `/api/vision/stream`, `/twin/` |

---

## Automated Tests

```bash
# Python suites (51 tests)
python -m pytest tests/vision tests/protocol tests/simulation tests/digital_twin -q

# Host C++ firmware harness (12,801 assertions)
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
