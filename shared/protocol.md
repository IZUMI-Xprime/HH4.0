# Controller Protocol (v1)

The firmware, the dashboard backend simulator and the vision app share one
newline-delimited JSON protocol. The same messages travel over USB CDC serial,
the optional Wi-Fi TCP server and the backend WebSockets.

## 1. Transports and framing

| Link | Default | Notes |
|---|---|---|
| USB CDC serial | 115200 baud, 8N1 | Firmware forces USB CDC on boot (`ARDUINO_USB_CDC_ON_BOOT=1`) because UART0 pins GPIO16/17 are Servo_3/I3. |
| TCP server | port 8765 | Optional firmware Wi-Fi server; one JSON object per line. |
| Backend WebSocket | `ws://127.0.0.1:8000/ws/dashboard` | Browser control channel. |
| Vision WebSocket | `ws://127.0.0.1:8000/ws/vision` | Camera channel; only `SET_POSITIONS`, `STOP`, `EMERGENCY_STOP`, `PING`; source is forced to `camera`. |
| Twin WebSocket | `ws://127.0.0.1:8000/ws/twin` | Read-only telemetry feed. Commands are rejected. |

- One JSON object per line (`\n` terminated) on serial/TCP.
- Firmware request buffer is 768 bytes. Longer lines are rejected.
- Backend WebSocket frames are capped at 65536 bytes.
- Every request may carry an optional `"id"` (integer or string); it is echoed
  in the response. The backend adds `request_id` on its WebSocket wrapper.
- Unknown fields are ignored. Unknown commands return `UNKNOWN_COMMAND`.

## 2. Response envelopes

```json
{"type":"ack","id":1,"command":"SET_POSITION","ok":true,"message":"ok","value":120.0}
{"type":"error","id":1,"command":"SET_POSITION","ok":false,"code":"OUT_OF_RANGE","message":"position outside limits"}
{"type":"telemetry","data":{...}}
{"type":"event","data":{"event":"estop","reason":"..."}}
{"type":"pong","id":1,"time_ms":12345}
{"type":"config","id":1,"config":{...}}
{"type":"gestures","id":1,"gestures":[...]}
```

`GET_STATUS` and `GET_CURRENT` return an `ack` followed immediately by a
`telemetry` message. Telemetry is also emitted periodically (100 ms).

### Error codes

`INVALID_JSON`, `INVALID_COMMAND`, `INVALID_ARGUMENT`, `OUT_OF_RANGE`,
`UNKNOWN_FINGER`, `DISABLED`, `FAULT_ACTIVE`, `WRONG_MODE`,
`SOURCE_NOT_ALLOWED`, `NOT_CALIBRATED`, `LIMIT_VIOLATION`, `STORAGE_FULL`,
`NOT_FOUND`, `NOT_READY`, `BUSY`, `UNKNOWN_COMMAND`, `FRAME_TOO_LONG`.

## 3. Modes, sources and priority

Modes: `MANUAL`, `CAMERA`, `GESTURE`, `DIGITAL_TWIN`, `CALIBRATION`, `SAFE`.
Boot state is `SAFE`; all fingers are disabled and relaxed (no PWM output).

Sources: `manual`, `camera`, `gesture`, `twin`, `calibration`, `system`.
If `source` is omitted it defaults to `manual` (except on the vision channel,
where the backend forces `camera`).

| Mode | Motion source accepted | Notes |
|---|---|---|
| `MANUAL` | `manual` | Dashboard sliders, jog, open/close, poses. |
| `CAMERA` | `camera` | Vision app; manual motion is rejected with `WRONG_MODE`. |
| `GESTURE` | `gesture` | `PLAY_GESTURE`; manual motion rejected. |
| `DIGITAL_TWIN` | `twin` | Reserved for twin-driven motion; the browser twin is read-only. |
| `CALIBRATION` | `calibration` | `CALIBRATE` actions; motion still allowed for positioning. |
| `SAFE` | none | No motion; `ENABLE` is rejected. |

Priority, highest first:

1. **Emergency stop** — accepted from every source, latches `estop=true`,
   enters `SAFE`, stops and disables all fingers. Motion commands return
   `FAULT_ACTIVE`. `CLEAR_ESTOP` requires `source=manual` and no latched finger
   faults; it leaves the hand in `SAFE` until a mode is selected.
2. **Hardware faults** — overcurrent latches a per-finger fault, stops that
   finger, holds its output attached and sets `enabled=false`. Other fingers
   keep working. `RESET_FAULT` is refused while the overload is still present.
   `CLEAR_ESTOP` is refused while any finger fault is latched.
3. **Manual** — dashboard operator.
4. **Camera** — vision app.
5. **Gesture** — gesture playback.

Only one motion source is accepted at a time, enforced by the mode/source
arbiter. The camera cannot switch modes; the operator selects `CAMERA` in the
dashboard. The firmware never switches servo power (there is no power-switch
hardware); "disable"/"relax" stop PWM output.

## 4. Commands

Angles are degrees in the servo's calibrated range. Fingers are `1..5`
(Thumb..Little); `finger: 0` means "all fingers" for hand-wide commands.

| Command | Fields | Description |
|---|---|---|
| `PING` | — | Returns `pong`. |
| `HELLO` | — | Identity, firmware version, `simulated` flag, finger count. |
| `GET_STATUS` | — | `ack` + immediate telemetry. |
| `GET_CURRENT` | — | `ack` + immediate telemetry. |
| `GET_CONFIG` | — | Hardware/pin/ADC/shunt facts and per-finger config. |
| `LIST_GESTURES` | — | Built-in and custom gestures with fractions/keyframes. |
| `EMERGENCY_STOP` / `ESTOP` | `reason?` | Highest-priority latch. |
| `CLEAR_ESTOP` | `source` | Manual only; requires no latched finger faults. |
| `SET_MODE` | `mode`, `source?` | Select operating mode. |
| `SET_FINGER_MODE` | `mode`: `auto`\|`manual`, `source?` | Switch between automatic limit-switch attachment detection and manual finger selection. |
| `SET_FINGER_SELECTION` | `fingers`: 5 booleans, `source?` | Manually enable visibility/control per finger (`[bool×5]`) and switch to `manual` finger mode. |
| `RESCAN_FINGERS` | `source?` | Re-scan `I1..I5` (`LOW` = attached at home) and switch to `auto` finger mode. |
| `SET_SAFE_BEHAVIOR` | `behavior`: `hold`\|`stop` | Camera link-loss behavior. |
| `SET_POSITION` | `finger`, `position` | Move one finger; out-of-range rejected. |
| `SET_POSITIONS` | `positions`: 5 numbers | Atomic five-finger move; one bad value rejects all. |
| `JOG` | `finger`, `delta` | Relative move, clamped to limits; returns clamped target in `value`. |
| `OPEN` / `CLOSE` | `finger?` (0 = all) | Move to calibrated open/closed angle. |
| `LOAD_POSE` | `name` | Load a controller-stored pose (custom gesture). |
| `PLAY_GESTURE` | `name` | Play a gesture; requires `GESTURE` mode. |
| `STOP` | `finger?` (0 = all) | Snap target to present trajectory position. |
| `ENABLE` | `finger?` (0 = all) | Attach PWM output; requires non-SAFE mode. |
| `DISABLE` | `finger?` (0 = all) | Stop and detach PWM output. |
| `RELAX` | `finger?` (0 = all) | Stop and release output (no holding torque). |
| `RESET_FAULT` | `finger?` (0 = all) | Clear latched fault if overload is gone; leaves finger disabled. |
| `SET_SPEED` | `finger`, `speed`, `accel?`, `jerk?` | Per-finger motion limits. |
| `SET_PROFILE` | `finger`, `profile`: `linear`\|`trapezoid`\|`scurve` | Trajectory profile. |
| `SET_GRIP_PROFILE` | `finger?`, `profile`: `gentle`\|`normal`\|`firm` | Scales speed and current thresholds only; never exceeds base limits. |
| `CALIBRATE` | `finger`, `action` | See below. |
| `SAVE_POSE` | `name` | Save current targets as a custom gesture (max 8 custom; 14 total). |
| `DELETE_POSE` | `name` | Delete a custom gesture; built-ins are protected. |

### CALIBRATE actions

| Action | Extra fields | Effect |
|---|---|---|
| `set_open` | — | Record present commanded angle as open reference. |
| `set_closed` | — | Record present commanded angle as closed reference. |
| `set_limits` | `min`, `max` | Set mechanical limits; must be valid and contain open/closed. |
| `set_current_baseline` | — | Capture idle current baseline; refused with `BUSY` while moving. |
| `set_force_calibration` | `n_per_a` (or `slope`), `offset_n` | Enable `estimated_force_n = n_per_a * current + offset_n`. |
| `clear_force_calibration` | — | Return `estimated_force_n` to `null`. |

Calibration changes are applied immediately and live in RAM on the firmware;
they are not written to NVS. Re-apply after a reboot.

## 5. Telemetry schema

Top level:

`protocol`, `firmware`, `board`, `mcu`, `simulated`, `timestamp_ms`, `mode`,
`estop`, `estop_reason`, `camera_link_lost`, `camera_loss_behavior`,
`gesture_playing`, `active_gesture`, `finger_select_mode` (`"auto"`\|`"manual"`),
`attached_fingers`, `configured_fingers`,
`position_feedback_available` (always `false`), `position_feedback_source`
(`"none"`), `inputs` (5 booleans, `true` when `I1..I5` active-LOW), `fingers` (5 objects).

Per finger:

- Identity/state: `id`, `name`, `configured`, `attached`, `selected`, `available`,
  `enabled`, `relaxed`, `fault`, `fault_code`, `calibrated`, `open_calibrated`,
  `closed_calibrated`, `baseline_calibrated`, `contact_detected`,
  `overcurrent_warning`, `limit_switch`, `limit_triggered`, `limit_direction`,
  `moving`.
- Position (open-loop): `commanded_position`, `estimated_position`,
  `target_position`, `position_feedback` (`"open_loop_trajectory"`).
  `commanded_position` and `estimated_position` are the trajectory reference,
  not a measured angle. There is no position sensor.
- Current/load: `current`, `peak_current`, `raw_adc`, `filtered_adc`,
  `shunt_voltage`, `baseline_current`, `idle_current`, `movement_current`,
  `current_deviation`, `load_level` (0..1 estimate), `estimated_force_n`
  (`null` unless force-calibrated), `force_calibrated`.
- Configuration: `speed_limit`, `max_current`, `motion_profile`,
  `grip_profile`, `min_angle`, `max_angle`, `open_angle`, `closed_angle`,
  `servo_gpio`, `current_gpio`, `input_gpio`.

`simulated: true` is always present in simulation mode. The dashboard shows a
`SIMULATION — NO HARDWARE` watermark and the twin shows `SIMULATED DATA`.

## 6. Backend REST and WebSocket API

| Endpoint | Description |
|---|---|
| `GET /api/health` | Server/device status, `simulated`, log path. |
| `GET /api/config` | Shared finger config and built-in gestures. |
| `GET /api/telemetry` | `{"data": telemetry, "health": {...}, "received_at": ...}`. |
| `POST /api/command` | Send one protocol command; returns the controller response. |
| `GET /api/poses` | List dashboard-saved poses. |
| `POST /api/poses` | Save `{name, angles[5], fractions?}`; name `[A-Za-z0-9_-]{1,23}`, not built-in. |
| `DELETE /api/poses/{name}` | Delete a saved pose. |
| `GET /api/twin/mapping` | `joint_mapping.yaml` plus `simulated`. |
| `GET /api/vision/status` | Live CV status (`active`, `camera_mode`, `pose`, `wrist`, `flexions`, `tips`); `STANDBY` when mode != `CAMERA`. |
| `GET /api/vision/frame` | Latest annotated CV JPEG frame (`200 image/jpeg` in `CAMERA` mode, `204` otherwise). |
| `GET /api/vision/stream` | Multipart MJPEG stream while controller is in `CAMERA` mode. |
| `GET /docs` | FastAPI OpenAPI UI. |

Dashboard WebSocket frames:

- Client → server: `{"type":"command","request_id":1,"message":{...}}` or
  `{"type":"ping"}`.
- Server → client: `{"type":"response","request_id":1,"response":{...}}`,
  `{"type":"telemetry","data":{...},"health":{...}}`, `{"type":"event",...}`,
  `{"type":"device_status",...}`, `{"type":"pong"}`.

`/ws/vision` accepts raw protocol commands (no `type` wrapper) plus
`vision_frame` JPEG preview updates (accepted only when controller mode is
`CAMERA`; `262144`-byte WS cap), returns raw controller responses (including
`mode` on `PING` `pong`), and forces `source=camera`. `/ws/twin` sends `hello`,
`telemetry` and `device_status`, answers `ping`, and rejects everything else with
`INVALID_COMMAND`.

## 7. Events

Controller events are forwarded as `{"type":"event","data":{"event":...}}`.
Examples: `estop`, `estop_cleared`, `fault`, `fault_reset`, `mode_changed`,
`camera_link_lost`, `camera_link_restored`, `gesture_started`,
`gesture_finished`, `pose_saved`, `pose_deleted`.

## 8. Simulator compatibility

`dashboard/backend/sim_hand.py` implements the same command set and telemetry
keys with `simulated: true`. It models open-loop trajectories, contact/load
current rise, overcurrent latching, camera watchdog, gestures and calibration.
It is a software model, not a hardware-in-the-loop test.
