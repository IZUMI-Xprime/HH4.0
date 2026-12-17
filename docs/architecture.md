# Architecture

```text
┌──────────────────────┐      ┌──────────────────────┐
│  Vision app (Python) │      │ Dashboard (browser)  │
│  OpenCV + MediaPipe  │      │ HTML/CSS/JS          │
│  flexion → angles    │      │ manual / gestures    │
└──────────┬───────────┘      └──────────┬───────────┘
           │ /ws/vision (camera)         │ /ws/dashboard (manual)
           └──────────────┬──────────────┘
                          ▼
             ┌──────────────────────────┐
             │ FastAPI backend          │
             │ single owner of link     │
             │ simulator | serial | tcp │
             └──────┬──────────┬────────┘
                    │          │ /ws/twin (read-only)
                    │          ▼
                    │   ┌──────────────────────────┐
                    │   │ Digital twin             │
                    │   │ ROS 2 bridge → /joint_states
                    │   │ browser viewer (/twin/)  │
                    │   └──────────────────────────┘
                    ▼
       ┌─────────────────────────────┐
       │ Firmware (ESP32-C6)         │
       │ HandController              │
       │  ├ SafetyManager            │
       │  ├ ControlArbiter           │
       │  ├ FingerController ×5      │
       │  │   ├ MotionPlanner        │
       │  │   ├ ServoManager         │
       │  │   └ CurrentMonitor      │
       │  ├ Calibration              │
       │  ├ GestureLibrary           │
       │  └ Communication            │
       └─────────────────────────────┘
```

## Firmware

- **Non-blocking C++** loop: `HandController::update(now_ms)` advances each
  finger trajectory, current monitor, safety watchdog and telemetry timer.
- **`FingerController`** owns one finger: motion planner, servo output, current
  monitor, calibration state, fault latch and grip profile. Five independent
  instances are configured from `firmware/src/config/finger_*.h`.
- **`MotionPlanner`** supports linear, trapezoid and S-curve profiles with
  per-finger speed/accel/jerk limits. Position is an open-loop trajectory
  reference; there is no position feedback.
- **`CurrentMonitor`** converts raw ADC to shunt voltage and current, filters
  it, tracks baseline/peak/deviation, estimates contact/load, and latches
  overcurrent faults. It never increases effort on overcurrent.
- **`SafetyManager`** holds e-stop latch, camera link watchdog and camera
  loss behavior (`hold` or `stop`).
- **`ControlArbiter`** enforces mode/source rules and priority: e-stop >
  hardware faults > manual > camera > gesture. One active motion source.
- **`GestureLibrary`** holds built-in gestures and up to 8 custom poses
  (14 total). Built-ins cannot be deleted.
- **`Communication`** parses newline JSON commands (768-byte cap), validates
  arguments, and emits ack/error/telemetry/event/config/gestures messages.
- **HAL** (`hal.h`, `hal_esp32.cpp`) isolates Arduino/ESP32 calls so the core
  can be compiled and tested on a host.

Boot state: `SAFE`, all fingers disabled/relaxed, no PWM until enabled.

## Vision

- `hand_tracker.py` wraps MediaPipe Hand Landmarker (with automatic
  `OpenCVHandDetector` contour fallback, built-in PC webcam selection, and
  fingertip/`POINTING` overlay); `finger_angle.py` computes a 3D wrist/palm
  frame (`WristFrame`) and 3D joint-angle flexion + thumb opposition;
  `calibration.py` stores two-point open/closed calibration; `motion_mapper.py`
  applies mapping, inversion, EMA smoothing, deadband, slew limiting, loss
  timeout and recovery frames; `communication.py` sends `SET_POSITIONS` /
  `STOP` / `EMERGENCY_STOP` / `PING` and CV preview JPEGs over backend
  WebSocket, direct serial or direct TCP.
- Camera gating: `camera.only_in_camera_mode: true` keeps the webcam closed
  unless the controller is in `CAMERA` mode.
- Loss of hand: after `loss_timeout_s`, the mapper applies `hold` (keep last
  command) or `stop` (send `STOP` once). Recovery requires `recovery_frames`
  valid frames.
- The camera cannot change modes. The operator selects `CAMERA` in the
  dashboard; manual motion is rejected while in `CAMERA` mode.
- `--source synthetic` runs without a camera using synthetic landmarks and is
  clearly labelled as simulation.

## Backend

- FastAPI app in `dashboard/backend/main.py`; single owner of the controller
  link (`device.py`). Modes: `simulate`, `serial`, `tcp`.
- `sim_hand.py` is a protocol-compatible simulator with `simulated: true`.
- `/ws/dashboard` for the browser, `/ws/vision` for the camera app (forced
  `source=camera`, restricted command set, plus `vision_frame` JPEG previews),
  `/ws/twin` read-only feed.
- REST: health, config, telemetry, command, poses, twin mapping, and mode-gated
  `/api/vision/status`, `/api/vision/frame`, `/api/vision/stream`.
- `persistence.py`: JSONL session logging, pose store, advisory finger health
  flags (`persistent_overload`, `high_movement_current`,
  `unusual_idle_current`, `possible_disconnected_actuator`).
- Static frontend served at `/`, twin viewer at `/twin/`.

## Dashboard

Dependency-free HTML/CSS/JS (`dashboard/frontend/`):

- Five finger panels: position slider + numeric input, Open/Close/Stop,
  Enable/Disable, Relax, jog buttons with configurable increments
  (0.5/1/2/5/10°) and adjustable jog speed, current graph, contact/fault/
  calibration indicators.
- Clearly separates commanded/trajectory-reference position from estimated
  open-loop state; shows a permanent open-loop notice.
- Global controls: open/close/stop/relax/enable all, reset faults, grip
  profile, camera loss behavior, e-stop and clear e-stop.
- Gesture library, saved poses, calibration panel, mode-exclusive Camera View
  (hidden outside `CAMERA` mode; expands in `CAMERA` mode while constraining
  motor control cards), session event feed.
- Simulation watermark when telemetry has `simulated: true`.

## Digital twin

- `digital_twin/joint_mapping.yaml` defines
  `joint_angle_rad = direction × (servo_angle_deg − zero_offset_deg) × (π/180) + offset_rad`.
- ROS 2 path: `modular_hand_bridge` subscribes to `/ws/twin`, maps
  `commanded_position` to joint angles, publishes `/joint_states` for
  `robot_state_publisher` + RViz2 with the URDF.
- Browser path: `/twin/` draws a placeholder primitive hand from `/ws/twin`
  with vendored Three.js. It is a preview, not a URDF renderer.
- Placeholder URDF: `robot_description/urdf/modular_hand.urdf`.

## Tests

- `tests/simulation` — direct simulator model tests.
- `tests/protocol` — backend REST/WebSocket/protocol integration tests.
- `tests/vision` — flexion, calibration, mapping, smoothing, loss/recovery,
  synthetic pipeline tests.
- `tests/digital_twin` — mapping, URDF structure, bridge helpers, twin feed.
- `tests/firmware` — host C++ harness for the portable firmware core.
- `scripts/run_tests.sh` runs the Python suites and the firmware harness.
