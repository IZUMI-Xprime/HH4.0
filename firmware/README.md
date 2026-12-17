# Firmware

Non-blocking C++ firmware for the modular five-finger hand on **PCB Cupid Glyph
C6 / ESP32-C6-MINI-1-N4**. Built with PlatformIO (Arduino-ESP32 core 3.x).

## Build and flash

```bash
python -m platformio run -d firmware
python -m platformio run -d firmware -t upload
python -m platformio monitor -d firmware
```

`platformio.ini` targets `espressif32@^8.0.0`, board `esp32-c6-devkitm-1`,
`ARDUINO_USB_CDC_ON_BOOT=1`, `ARDUINO_USB_MODE=1`, and `CORE_DEBUG_LEVEL=0`.
UART0 pins GPIO16/17 are used by `Servo_3` and `I3`, so the firmware uses
native USB CDC (`HWCDC` with `16 KB` TX / `2 KB` RX buffers) for the protocol
link.

Verified on hardware (**ESP32-C6 on `COM8`** + **Servo 1**): flashed via
PlatformIO, validated clean JSON boot telemetry, eFuse-calibrated `ADC_6db`
shunt sensing (`analogReadMilliVolts` with internal weak pull-down for open
inputs), full `0.0°–180.0°` travel limits on all five channels, and live
actuation. Full multi-finger mechanical/stall bench calibration remains
to be completed on the assembled fingers.

## Layout

| File | Purpose |
|---|---|
| `src/hardware_config.h` | Authoritative MCU, pin, shunt, ADC, PWM, transport constants. |
| `src/config/finger_1..5.h` | Per-finger config (`0–180°` limits + placeholder open/closed/current defaults). |
| `src/finger_config.*` | Config structs and validation. |
| `src/types.*` | Enums, result codes, string conversions. |
| `src/hal.h`, `src/hal_esp32.*` | Hardware abstraction (Arduino/ESP32 implementation). |
| `src/MotionPlanner.*` | Linear, trapezoid and S-curve trajectories. |
| `src/ServoManager.*` | LEDC PWM output, attach/detach, pulse limits. |
| `src/CurrentMonitor.*` | ADC → shunt voltage → current, filter, contact/load, overcurrent. |
| `src/Calibration.*` | Open/closed/limits helpers and fraction mapping. |
| `src/FingerController.*` | One finger: planner, servo, current, fault, calibration. |
| `src/SafetyManager.*` | E-stop latch, camera watchdog, loss behavior. |
| `src/ControlArbiter.*` | Mode/source rules and priority. |
| `src/GestureLibrary.*` | Built-in gestures and custom poses. |
| `src/HandController.*` | Five-finger coordinator and command handlers. |
| `src/Communication.*` | Newline JSON protocol parser/emitter. |
| `src/main.cpp` | Arduino setup/loop. |
| `lib/ArduinoJson/` | Vendored ArduinoJson 7.4.2. |

## Safety behavior

- Boot state is `SAFE`; all fingers disabled/relaxed, no PWM until enabled.
- Priority: e-stop > hardware faults > manual > camera > gesture.
- One active motion source, enforced by mode/source arbitration.
- Overcurrent latches a per-finger fault, stops that finger, holds its output
  attached and leaves the other fingers working. It never increases effort.
- E-stop latches from any source, stops/disables all fingers and enters `SAFE`.
- Camera watchdog: 750 ms without a camera command triggers `hold` or `stop`.
- There is no hardware power switch; disable/relax only stop PWM output.
- No position feedback is claimed; position is the open-loop trajectory
  reference. Current/contact is an estimate, not calibrated Newtons.

## Hardware assumptions

See `docs/hardware_mapping.md` and `firmware/src/hardware_config.h`. All
mechanical limits, pulse limits, current thresholds and ADC calibration are
placeholders. The shunt bank is `1 Ω || 2.2 Ω || 4.7 Ω || 10 Ω = 0.5658 Ω`
with no amplifier; ADC full scale is nominally 1.9 V at 6 dB attenuation.

## Host tests

The portable core can be compiled with a host C++ compiler:

```bash
bash tests/firmware/run_firmware_tests.sh
```

The harness compiles cleanly with `-std=c++17 -Wall -Wextra -Werror` and
passed **12,801 / 12,801 checks** (`tests/firmware/run_firmware_tests.sh`). On
hosts where Windows Application Control blocks direct `.exe` execution
(`WinError 4551`), `run_firmware_tests.sh` automatically runs the compiled test
DLL via `run_firmware_dll.py`.
