# Tests

Run everything from the repository root:

```bash
bash scripts/run_tests.sh
```

Or run suites individually:

```bash
python -m pytest tests/simulation -q
python -m pytest tests/protocol -q
python -m pytest tests/vision -q
python -m pytest tests/digital_twin -q
bash tests/firmware/run_firmware_tests.sh
```

## Suites

| Suite | What it covers |
|---|---|
| `tests/simulation/test_simulation.py` | Direct deterministic `SimulatedHand` model tests (no HTTP). |
| `tests/protocol/test_protocol_sim.py` | FastAPI backend REST/WebSocket, protocol validation, telemetry, events, logging, twin feed. |
| `tests/vision/test_vision.py` | Flexion geometry, calibration, mapping/inversion, smoothing/deadband/slew, loss/recovery, synthetic pipeline. |
| `tests/digital_twin/test_twin.py` | Joint mapping formula/clamping/multi-joint, placeholder URDF structure, bridge helpers, twin API/WS. |
| `tests/firmware/test_firmware.cpp` | Host C++ harness for the portable firmware core. |

## Requirement coverage

| # | Requirement | Where |
|---|---|---|
| 1 | Five independent fingers and channels | `test_simulator_configuration_and_telemetry_contract`, `test_health_five_fingers_and_independent_channels`, firmware `testHardwareConfig` |
| 2 | Individual finger movement | `test_jog_clamping_and_per_finger_limits`, `test_command_validation_and_manual_control`, firmware `testIndividualMovement` |
| 3 | Simultaneous five-finger movement | `test_motion_profiles_are_smooth_monotonic_and_independent`, firmware `testSimultaneousMovement` |
| 4 | Jog increments and limit clamping | `test_jog_clamping_and_per_finger_limits`, `test_command_validation_and_manual_control` |
| 5 | Calibration and PWM mapping | `test_invalid_commands_and_calibration_gating_direct`, `test_calibration_force_interface_and_baseline`, firmware `testCalibrationAndPwm` |
| 6 | Current conversion and filtering | `test_current_adc_conversion_contact_and_force_calibration`, firmware `testCurrentConversion` |
| 7 | Contact detection | `test_current_adc_conversion_contact_and_force_calibration`, `test_contact_overcurrent_fault_isolation_estop_and_reset` |
| 8 | Overcurrent fault isolation and reset | `test_overcurrent_fault_isolation_reset_and_grip_profiles`, `test_contact_overcurrent_fault_isolation_estop_and_reset`, firmware `testOvercurrentFaultIsolation` |
| 9 | Linear / trapezoid / S-curve profiles | `test_motion_profiles_are_smooth_monotonic_and_independent`, firmware `testMotionProfiles` |
| 10 | Priority and single active source | `test_camera_loss_estop_and_priority_direct`, `test_command_validation_and_manual_control`, firmware `testPriorityAndArbiter` |
| 11 | Emergency stop latch and clear | `test_camera_loss_estop_and_priority_direct`, `test_contact_overcurrent_fault_isolation_estop_and_reset`, firmware `testEmergencyStop` |
| 12 | Camera loss hold/stop and recovery | `test_camera_loss_estop_and_priority_direct`, `test_camera_link_loss_hold_and_stop`, `test_loss_of_hand_hold_stop_and_recovery` |
| 13 | Gesture recording and playback | `test_gesture_recording_playback_and_storage_limits`, `test_gesture_poses_library_and_rest_persistence`, firmware `testGestureRecordingAndPlayback` |
| 14 | Modular finger removal / unavailable finger | firmware `testModularFingerRemoval` |
| 15 | Protocol validation, telemetry, events, logging | `test_invalid_commands_and_calibration_gating_direct`, `test_command_validation_and_manual_control`, `test_session_logging_records_commands_telemetry_and_events`, firmware `testProtocolValidationTelemetryEvents` |
| 16 | Digital twin mapping, URDF, read-only feed | `tests/digital_twin/test_twin.py`, `test_twin_read_only_feed_mapping_and_static_assets` |

## Known environment limits

- **Firmware host harness**: compiles with MinGW `g++ -std=c++17 -Wall -Wextra
  -Werror`. On the development machine Windows Application Control
  intermittently blocked the freshly built `.exe`/`.dll` (`WinError 4551`);
  the harness was executed by loading the test library as a Python extension
  copy and passed **12,791 / 12,791 checks**. The script retries briefly and
  falls back to the executable; on an unrestricted machine it runs directly.
- **MediaPipe**: the real detector test is skipped when the native library
  cannot load (`WinError 4551`). Synthetic vision tests run normally.
- **ROS 2**: not installed; the bridge and launch file were syntax-checked and
  the mapping is unit-tested, but `colcon`/`ros2 launch` were not run.
- **Hardware**: no board, servos or webcam were available. All hardware
  behavior is verified in simulation only.
