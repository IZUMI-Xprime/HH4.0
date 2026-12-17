# Troubleshooting

## Backend / dashboard

**Dashboard does not load**
- Start the backend from the repository root:
  `python dashboard/backend/main.py --mode simulate`.
- Open `http://127.0.0.1:8000/`. Check `curl http://127.0.0.1:8000/api/health`.
- If port 8000 is busy, pass `--port 8001` and update
  `vision/config.yaml` `transport.backend_url`.

**Telemetry shows `simulated: true`**
- The backend is in `simulate` mode (default). No hardware is connected. This
  is intentional and is shown by the watermark and twin chip.

**Serial mode cannot connect**
- Check the port name (`--serial COM5` on Windows, `/dev/ttyACM0` on Linux).
- The firmware uses USB CDC; UART0 is not used. Install the ESP32 USB serial
  driver if the port does not appear.
- Only one process can own the serial port. Stop other serial monitors.
- The backend is the single owner of the link; do not also open the port from
  the vision app in `serial` transport mode.

**TCP mode cannot connect**
- Default `--tcp-host 192.168.4.50 --tcp-port 8765`. Confirm the controller is
  on the same network and the firmware TCP server is enabled.

**Commands return `WRONG_MODE` / `SOURCE_NOT_ALLOWED`**
- Motion commands only work in the matching mode: manual in `MANUAL`, camera
  in `CAMERA`, gestures in `GESTURE`. The camera cannot switch modes.
- `ENABLE` is rejected in `SAFE`. Select a mode first.
- `CLEAR_ESTOP` requires `source=manual` and no latched finger faults.

**Commands return `FAULT_ACTIVE`**
- E-stop is latched, or the finger has an overcurrent fault. Remove the load,
  `RESET_FAULT`, then `ENABLE`. If e-stop is latched, clear faults first, then
  `CLEAR_ESTOP`, then select a mode and enable.

**Pose saved in the dashboard is not in `LIST_GESTURES`**
- Dashboard poses are stored by the backend (`/api/poses`). The dashboard loads
  them with `SET_POSITIONS` using the saved angles. `SAVE_POSE` stores a pose
  in the controller's custom gesture table (RAM, lost on reboot).

## Firmware build / flash

**PlatformIO not found**
- Use `python -m platformio run -d firmware` (or install PlatformIO CLI).

**Build fails on `DISABLED`**
- Arduino defines a `DISABLED` GPIO macro. The enum member is named
  `DISABLED_STATE`; the protocol string remains `"DISABLED"`. Do not rename it
  back.

**Board browns out when servos move**
- The schematic puts the servo 5 V rail on the USB/5 V net. Five servos can
  exceed USB VBUS capacity. Use a separate 5 V servo supply with a common
  ground. This is a hardware limitation, not a firmware setting.

**Current readings look wrong**
- ADC full scale (1.9 V nominal), zero-current offset and shunt tolerance are
  placeholders. Measure them on the bench and update
  `firmware/src/hardware_config.h` / per-finger configs.
- The 1 kΩ series resistor is not part of the sense conversion. Do not tie the
  servo return to GND elsewhere or the shunt bank is bypassed.

**Calibration lost after reboot**
- Firmware calibration is RAM-only. Re-apply open/closed/limits/baseline after
  each reboot.

## Vision

**`OSError: [WinError 4551]` / MediaPipe native DLL blocked**
- If Windows Application Control blocks MediaPipe, `vision/main.py`
  automatically falls back to `OpenCVHandDetector` (skin/contour 21-landmark
  approximation) when `tracking.opencv_fallback: true` in `vision/config.yaml`,
  or use `--source synthetic` without a camera.

**No hand detected**
- Check lighting, camera index, `tracking.min_confidence`, and the handedness
  filter (`any` by default).
- Ensure `vision/models/hand_landmarker.task` exists; the app downloads it if
  missing and network access is available.

**Hand moves the wrong direction or wrong finger**
- Adjust `mapping.human_to_servo` and `mapping.invert` in `vision/config.yaml`.
- Re-run two-point calibration (press `C` in the preview).

**Camera commands rejected**
- Select `CAMERA` mode in the dashboard and enable the fingers first. The
  vision channel only accepts `SET_POSITIONS`, `STOP`, `EMERGENCY_STOP`,
  `PING`, and forces `source=camera`.

**Camera stays OFF / Camera View hidden**
- By design (`camera.only_in_camera_mode: true`), the webcam and dashboard
  **Camera View** are active **only** in `CAMERA` mode. Select **Camera** in the
  dashboard to open the webcam and show Camera View; pass `--always-on` to
  `vision/main.py` if standalone capture is desired.

**Camera link lost**
- The firmware watchdog marks `camera_link_lost` after 750 ms without a camera
  command while in `CAMERA` mode. It applies `hold` or `stop` per
  `SET_SAFE_BEHAVIOR`; switching modes clears the flag, and a new camera command
  restores the link.

## Digital twin

**ROS 2 launch/build fails**
- ROS 2 was not installed on the development machine; the bridge was
  syntax-checked and its mapping unit-tested, not launched. Build on a machine
  with ROS 2 (`colcon build --packages-select modular_hand_bridge`).
- If `joint_mapping.yaml` is not found after install, pass
  `mapping_file:=/absolute/path/to/digital_twin/joint_mapping.yaml`.

**Twin shows placeholder geometry**
- The supplied URDF is a placeholder primitive model. Replace it and update
  `joint_mapping.yaml` with the real joint names/axes/limits.

**Twin does not move**
- Confirm the backend is running and `/ws/twin` sends telemetry. The twin is
  read-only and follows `commanded_position`; it cannot drive the hand.

## Tests

**Firmware host tests cannot execute on Windows**
- The harness compiles with MinGW `g++ -Wall -Wextra -Werror`. Windows
  Application Control can block a freshly built `.exe` or `.dll`
  (`WinError 4551`) while it is being scanned. The script retries briefly and
  falls back to the executable. If both stay blocked, run
  `bash tests/firmware/run_firmware_tests.sh` on an unrestricted machine or in
  CI, or copy the built DLL to a `.pyd` file and load it with `ctypes` after
  the scan completes.

**MediaPipe test skipped**
- `tests/vision` skips the real MediaPipe detector test when the native library
  cannot load. The synthetic pipeline tests still run.

**Protocol tests fail intermittently**
- Telemetry is published every 100 ms. Tests use `GET_STATUS`/`snapshot` or
  wait for telemetry instead of reading `/api/telemetry` immediately after a
  command.
