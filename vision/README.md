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

Start the dashboard backend first (simulation or real hardware), select
`CAMERA` mode and enable the fingers in the dashboard, then:

```bash
# Real camera (default camera 0)
python vision/main.py

# Start tracking immediately
python vision/main.py --start-tracking

# No camera: synthetic landmarks (clearly labelled simulation)
python vision/main.py --source synthetic --start-tracking --no-display --max-frames 150

# Direct links instead of the backend
python vision/main.py --transport serial
python vision/main.py --transport tcp
```

Options: `--config`, `--source` (camera index, video path, MJPEG URL or
`synthetic`), `--transport backend|serial|tcp`, `--start-tracking`,
`--no-display`, `--max-frames`, `--max-seconds`.

## Preview controls

- `SPACE` — start/stop tracking
- `C` — two-point open/closed visual calibration
- `E` — emergency stop
- `Q` — quit

The preview shows landmarks, per-finger flexion, mapped targets, calibration
state and a `SIMULATION` banner in synthetic mode.

## Pipeline

1. `hand_tracker.py` — MediaPipe Hand Landmarker, handedness/confidence filter.
2. `finger_angle.py` — geometric joint-angle flexion for thumb..little.
3. `calibration.py` — two-point open/closed raw range, saved to
   `vision/calibration.json`.
4. `motion_mapper.py` — human→servo mapping, inversion, EMA smoothing,
   deadband, slew limit, loss timeout, recovery frames, hold/stop safe behavior.
5. `communication.py` — backend WebSocket (default), direct serial or TCP.
   Sends `SET_POSITIONS`, `STOP`, `EMERGENCY_STOP`, `PING`.

## Configuration

`vision/config.yaml`:

- `camera.source/width/height/mirror_preview`
- `tracking.*` — model, confidence, handedness, sensitivity, deadband,
  smoothing, slew rate, command rate, loss timeout, recovery frames, safe
  behavior, preview window.
- `mapping.human_to_servo`, `mapping.invert`, `mapping.robot_config`
- `calibration.file/samples/min_span/default_open/default_closed`
- `transport.mode/backend_url/serial_port/baud/tcp_host/tcp_port`

## Safety

- The camera cannot switch modes. The operator must select `CAMERA` mode.
- Loss of hand applies `hold` or `stop` after `loss_timeout_s`.
- The firmware camera watchdog independently applies `hold`/`stop` after
  750 ms without camera commands.
- Vision never sends manual commands; the backend forces `source=camera`.

## Limits observed on the development machine

- No webcam was available.
- MediaPipe's native library was blocked by Windows Application Control
  (`WinError 4551`), so real-hand detection could not run here. The synthetic
  pipeline ran end-to-end against the simulated backend and moved all five
  fingers with contact detected.
- Run real camera tracking on an unrestricted machine.
