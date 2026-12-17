# Dashboard

FastAPI backend + dependency-free browser frontend for manual control,
gestures, calibration, current monitoring and the digital-twin feed.

## Run

From the repository root:

```bash
# Simulation (default): no hardware, telemetry has simulated=true
python dashboard/backend/main.py --mode simulate

# Real controller over USB CDC serial
python dashboard/backend/main.py --mode serial --serial COM5 --baud 115200

# Real controller over Wi-Fi TCP
python dashboard/backend/main.py --mode tcp --tcp-host 192.168.4.50 --tcp-port 8765
```

Open `http://127.0.0.1:8000/`. API docs: `http://127.0.0.1:8000/docs`.
Twin viewer: `http://127.0.0.1:8000/twin/`.

Options: `--host` (default `127.0.0.1`; use `0.0.0.0` for LAN), `--port`,
`--data-dir`, `--robot-config`, `--frontend`, `--twin-dir`, `--no-log`.

## Features

- **Five finger panels**: position slider and numeric input, Open / Close /
  Stop, Enable / Disable, Relax, jog buttons with increments 0.5 / 1 / 2 / 5 /
  10° and adjustable jog speed, live current graph, contact / fault /
  calibration indicators.
- **Open-loop clarity**: commanded/trajectory-reference position and estimated
  open-loop state are shown separately. A permanent notice states that the
  servos have no position feedback and that current/contact is an estimate,
  not calibrated Newtons.
- **Global controls**: Open all, Close all, Stop all, Relax all, Enable all,
  Reset faults, grip profile (gentle/normal/firm), camera loss behavior
  (hold/stop), emergency stop and clear e-stop.
- **Modes**: Manual, Camera, Gesture, Twin, Calibration, Safe. Manual buttons
  switch to MANUAL mode; e-stop always has priority.
- **Gesture library**: built-in gestures and controller custom poses; playback
  switches to GESTURE mode.
- **Saved poses**: saved to the backend (`dashboard/backend/data/poses.json`)
  and to the controller gesture table; loaded in MANUAL mode via
  `SET_POSITIONS`.
- **Calibration panel**: jog each finger, capture open/closed, set limits,
  capture current baseline, optional force calibration.
- **Mode-exclusive Camera View**: Visible and active only in `CAMERA` mode
  (completely hidden in all other modes); expands to fill the lower workbench
  with the live CV feed, wrist 3D RPY, and 5 fingertip states while constraining
  manual controls on the five finger cards.
- **Session activity feed** and JSONL session logs in
  `dashboard/backend/data/logs/`.
- **Simulation watermark** (`SIMULATED: TRUE`) when telemetry has `simulated: true`.

## Backend structure

| File | Purpose |
|---|---|
| `backend/main.py` | FastAPI app, REST, WebSockets, static mounts, CLI. |
| `backend/device.py` | Single owner of the controller link (simulate/serial/tcp). |
| `backend/sim_hand.py` | Protocol-compatible simulator (`simulated: true`). |
| `backend/persistence.py` | JSONL logger, pose store, advisory finger health. |
| `frontend/index.html` | Dashboard markup. |
| `frontend/styles.css` | Styling. |
| `frontend/app.js` | WebSocket client, rendering, controls. |

## API summary

- `GET /api/health`, `GET /api/config`, `GET /api/telemetry`
- `POST /api/command` — one protocol command
- `GET/POST /api/poses`, `DELETE /api/poses/{name}`
- `GET /api/twin/mapping`
- `GET /api/vision/status`, `GET /api/vision/frame`, `GET /api/vision/stream` — mode-gated CV preview status, latest JPEG, and MJPEG stream (standby / `204` outside `CAMERA` mode)
- `WS /ws/dashboard` — browser control channel
- `WS /ws/vision` — camera channel (forced `source=camera`, restricted commands, preview `vision_frame` relay)
- `WS /ws/twin` — read-only telemetry feed

See `shared/protocol.md` for the full command and telemetry specification.

## Notes and limits

- The backend is the single owner of the serial/TCP link. Do not open the same
  port from another program.
- In simulation mode all data is synthetic. No physical hardware was tested.
- The frontend is dependency-free and uses no build step. It was checked in the
  browser preview against the simulated backend: all five finger cards render,
  mode switching works, Close and Jog move the targets, and the console has no
  errors. The twin viewer also connects and updates its joint HUD. A manual
  visual review on a full desktop screen is still recommended.
