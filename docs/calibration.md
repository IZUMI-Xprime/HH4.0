# Calibration

There are four separate calibrations. Do not confuse them:

1. **Servo open/closed/limits** — mechanical angle references per finger.
2. **Current baseline** — idle current offset per finger.
3. **Force calibration** — optional external mapping from current to Newtons.
4. **Vision visual calibration** — two-point human-hand open/closed range.

All firmware calibration values are held in RAM and applied immediately. They
are **not** saved to NVS; re-apply them after a reboot. The dashboard's saved
poses are persisted by the backend in `dashboard/backend/data/poses.json`.

## 1. Servo open/closed/limits

The firmware boots uncalibrated with placeholder values from
`firmware/src/config/finger_*.h`. Calibration is done in `CALIBRATION` mode.

Procedure for each finger:

1. Select `CALIBRATION` mode in the dashboard and enable the finger.
2. Jog or set the finger to the fully open mechanical position.
3. Send `CALIBRATE` with `action: "set_open"`. The present commanded angle is
   recorded as `open_angle`.
4. Move to the fully closed position and send `action: "set_closed"`.
   `calibrated` becomes `true` only when both open and closed are captured.
5. Optionally set safe mechanical limits with `action: "set_limits"`,
   `min`, `max`. Limits must be valid, inside the PWM range, and must contain
   the open/closed angles; otherwise `LIMIT_VIOLATION` is returned.

Notes:

- `open_angle` and `closed_angle` are **commanded** angles, not measured
  angles. The hobby servos have no position feedback.
- `JOG` clamps at the limits; `SET_POSITION` rejects out-of-range values.
- Gesture fractions map `0.0 = open_angle`, `1.0 = closed_angle`.
- Other fingers keep their own calibration state when one finger changes.

## 2. Current baseline

With the finger still and unloaded, send `CALIBRATE` with
`action: "set_current_baseline"`. The command is refused with `BUSY` while the
finger is moving. The captured value becomes `baseline_current` and is used
for `current_deviation`, contact detection and load estimation.

- Contact detection is a current-rise estimate above the baseline, not a force
  sensor.
- `load_level` is a normalized 0..1 estimate.
- `estimated_force_n` remains `null` unless force calibration is set.

## 3. Force calibration (optional)

Only if an external force measurement has been made, send `CALIBRATE` with
`action: "set_force_calibration"`, `n_per_a` (or `slope`) and `offset_n`.
Telemetry then reports:

```text
estimated_force_n = n_per_a × current + offset_n
```

`clear_force_calibration` returns `estimated_force_n` to `null`. Without this
step, never interpret current or `load_level` as calibrated Newtons.

## 4. Vision visual calibration

The vision app maps human-hand flexion to robot servo angles. Raw flexion is
roughly `0` (straight) to `1` (folded). Two-point calibration records the raw
values for a fully open and a fully closed human hand.

- In the OpenCV preview: press `C` to start calibration, show an open hand,
  then a closed hand. `samples` frames are averaged per pose.
- `min_span` (default 0.15) rejects an open/closed pair that is too close.
- The result is saved to `vision/calibration.json` and loaded on the next run.
- Without a file, camera mode uses `calibration.default_open` /
  `default_closed` from `vision/config.yaml` — placeholders that must be
  recalibrated for the real camera, hand size and mounting position.
- Synthetic mode (`--source synthetic`) uses the exact synthetic generator
  range unless a saved calibration file exists. It is labelled
  `calibration=synthetic` and `simulated=True`.

Mapping and shaping controls in `vision/config.yaml`:

- `mapping.human_to_servo` — human finger → robot finger 1..5.
- `mapping.invert` — per robot finger, in Servo_1..Servo_5 order.
- `tracking.sensitivity`, `deadband`, `smoothing_alpha` (EMA),
  `max_rate_deg_s` (slew limit), `command_rate_hz`.
- `tracking.loss_timeout_s`, `recovery_frames`, `safe_behavior`
  (`hold` or `stop`).

## 5. Digital twin mapping

`digital_twin/joint_mapping.yaml` is a separate calibration from servo
calibration:

```text
joint_angle_rad = direction × (servo_angle_deg − zero_offset_deg) × (π/180) + offset_rad
```

It uses `commanded_position` (open-loop trajectory reference), clamps to
`lower_rad`/`upper_rad` when `clamp_to_limits: true`, and supports multiple
URDF joints per `finger_id`. The current values are placeholders for the
placeholder URDF. Update them with the real URDF.

## 6. Verification checklist

- [ ] Each finger open/closed captured and `calibrated: true`.
- [ ] Limits contain open/closed and reject reversed values.
- [ ] Current baseline captured while still.
- [ ] Overcurrent stops only the affected finger; other fingers still move.
- [ ] E-stop latches from any source; `CLEAR_ESTOP` requires manual source and
      no latched finger faults.
- [ ] Vision open/closed calibration span is at least `min_span`.
- [ ] Force values stay `null` unless explicitly calibrated.
