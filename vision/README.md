# Vision

Computer-vision hand tracking that maps human finger flexion to the five robot
servo angles. Uses OpenCV and MediaPipe Hand Landmarker.

## Install

```bash
python -m pip install -r vision/requirements.txt
```

The model file `vision/models/hand_landmarker.task` is included; if missing,
the app downloads it from `tracking.model_url` in `vision/config.yaml`.

## Run

Start the dashboard backend first (simulation or real hardware):

```bash
# Built-in PC camera (stays OFF until controller enters CAMERA mode)
python vision/main.py --start-tracking

# Real camera (keep open even outside CAMERA mode)
python vision/main.py --start-tracking --always-on

# No camera: synthetic 21-landmark 3D hand (clearly labelled simulation)
python vision/main.py --source synthetic --start-tracking --no-display --max-frames 150

# Direct links instead of the backend
python vision/main.py --transport serial
python vision/main.py --transport tcp
```

Options: `--config`, `--source` (`pc`, camera index, video path, MJPEG URL or
`synthetic`), `--transport backend|serial|tcp`, `--start-tracking`,
`--no-display`, `--always-on`, `--max-frames`, `--max-seconds`.

## Preview controls

- `SPACE` — start/stop tracking
- `C` — two-point open/closed visual calibration
- `E` — emergency stop
- `Q` — quit

The preview shows landmarks, per-finger flexion, mapped targets, calibration
state and a `SIMULATION` banner in synthetic mode.

## Pipeline

1. `hand_tracker.py` — Built-in PC camera selector, MediaPipe 21-point 3D/2D
   Hand Landmarker, OpenCV contour fallback (`OpenCVHandDetector`), skeleton,
   fingertips (`T, I, M, R, L`), and `POINTING` overlay.
2. `finger_angle.py` — Local 3D wrist/palm coordinate frame (`WristFrame`),
   invariant palm-tilt occlusion check, 3D bend & thumb opposition.
3. `calibration.py` — two-point open/closed raw range, saved to
   `vision/calibration.json`.
4. `motion_mapper.py` — human→servo mapping, inversion, EMA smoothing,
   deadband, slew limit, loss timeout, recovery frames, hold/stop safe behavior.
5. `communication.py` — backend WebSocket (default), direct serial or TCP.
   Sends `SET_POSITIONS`, `STOP`, `EMERGENCY_STOP`, `PING`, and non-blocking
   up-to-`640px` CV preview frames (`vision_frame`).

## Configuration

`vision/config.yaml`:

- `camera.source/only_in_camera_mode/prefer_builtin/exclude_external/backend/width/height/mirror_preview`
- `tracking.*` — model, confidence, `use_world_landmarks`, 3D wrist/occlusion
  limits (`max_wrist_tilt_deg`, `min_palm_facing`, `min_palm_scale`), OpenCV
  fallback options, sensitivity, deadband, smoothing, slew rate, command rate,
  loss timeout, recovery frames, safe behavior, preview window.
- `mapping.human_to_servo`, `mapping.invert`, `mapping.robot_config`
- `calibration.file/samples/min_span/default_open/default_closed`
- `transport.mode/backend_url/serial_port/baud/tcp_host/tcp_port/heartbeat_s`

## Safety

- The camera cannot switch modes. The operator must select `CAMERA` mode.
- With `only_in_camera_mode: true` (default), the physical webcam stays closed
  until the controller enters `CAMERA` mode.
- Loss of hand or edge-on occlusion holds the last safe command (`hold`) or sends
  `STOP` once (`stop`) after `loss_timeout_s`.
- The firmware camera watchdog independently applies `hold`/`stop` after
  750 ms without camera commands.
- Vision never sends manual commands; the backend forces `source=camera`.

## Verification on hardware

Verified live on the PC's built-in `USB2.0 HD UVC WebCam` with MediaPipe 21-point
3D tracking: camera automatically powers ON/OFF across `SAFE`/`MANUAL` ↔
`CAMERA` transitions, streams fingertip + `POINTING` frames to the dashboard,
and holds steady across wrist rotations without false disconnects.
