# Hardware Mapping

All hardware facts are centralized in `firmware/src/hardware_config.h`. The
control code never hard-codes a GPIO. This document mirrors that file and
records what is known from the supplied schematic and what still needs bench
verification.

## Evidence sources

- Schematic image: `WhatsApp Image 2026-12-16 at 11.41.07 PM.jpeg` (`[SCH]`).
- Board/MCU documentation for PCB Cupid Glyph C6 and Espressif ESP32-C6 (`[DOC]`).
- CAD image: `WhatsApp Image 2026-12-16 at 11.44.17 PM.jpeg` — single-finger
  shape only; **no legible dimensions or joint limits**.
- Anything marked `[TODO]` is an assumption or placeholder and must be measured.

## Controller

- Board: **PCB Cupid Glyph C6 (GD002)**, schematic symbol U1 `GLYPH C6`.
- Module: **ESP32-C6-MINI-1-N4** — single-core RISC-V at 160 MHz, 4 MB flash,
  Wi-Fi 6 / BLE, 12-bit ADC1, LEDC PWM on the GPIO matrix.
- No I2C bus is available: the pins named SDA/SCL (GPIO4/GPIO5) are used by
  `CS_2` and `CS_3`.
- UART0 pins GPIO16/17 are used by `Servo_3` and `I3`, so the firmware uses USB
  CDC (`ARDUINO_USB_CDC_ON_BOOT=1`) and does not use UART0.

## Pin map

| Function | Schematic net | Board alias | ESP32-C6 GPIO | Notes |
|---|---|---|---|---|
| Servo 1 PWM | `Servo_1` | D9 | **9** | Strapping pin (BOOT) |
| Servo 2 PWM | `Servo_2` | D15 | **15** | Strapping pin (JTAG source) |
| Servo 3 PWM | `Servo_3` | TX | **16** | UART0 TX not used |
| Servo 4 PWM | `Servo_4` | A0 | **0** | — |
| Servo 5 PWM | `Servo_5` | D7 | **7** | — |
| Current 1 | `CS_1` | A3 | **3** | ADC1_CH3 |
| Current 2 | `CS_2` | SDA | **4** | ADC1_CH4, strapping pin |
| Current 3 | `CS_3` | SCL | **5** | ADC1_CH5, strapping pin |
| Current 4 | `CS_4` | A2 | **2** | ADC1_CH2 |
| Current 5 | `CS_5` | A1 | **1** | ADC1_CH1 |
| Input 1 | `I1` | D8 | **8** | Active-low, external 4.7 kΩ pull-up |
| Input 2 | `I2` | D6 | **6** | Active-low, external 4.7 kΩ pull-up |
| Input 3 | `I3` | RX | **17** | Active-low, external 4.7 kΩ pull-up |
| Input 4 | `I4` | D18 | **18** | Active-low, external 4.7 kΩ pull-up |
| Input 5 | `I5` | D14 | **14** | Active-low, external 4.7 kΩ pull-up |
| External LED | `LED` | MI | **23** | **Not** the on-board LED |

`I1..I5` are wired to normally-open limit switches (`COM` -> `I_n`, `NO` -> `GND`,
with external 4.7 kΩ pull-ups + `INPUT_PULLUP`):
- **Boot / `AUTO` presence:** `I_n == LOW` attaches that finger (starting in
  home-switch clearance until `I_n` opens `HIGH`).
- **Active-LOW limit trip:** Once clear (`HIGH`), a `HIGH -> LOW` transition
  triggers `LIMIT_TRIGGERED`, stops motion in that direction, and permits
  reversing off the switch until `I_n` returns `HIGH`.
- **`MANUAL` override:** `SET_FINGER_MODE` / `SET_FINGER_SELECTION` lets an
  operator force any subset of channels visible/active in the dashboard.

> The Glyph C6 on-board LED is GPIO14, which is `I5` on this PCB. Do not drive
> GPIO14 as an LED. The external `LED` net is GPIO23.

`hardware_config.h` contains a `static_assert` that fails compilation if any
two functions share a GPIO.

## Current sensing

Each servo header has:

- pin 3 = servo signal
- pin 2 = +5 V
- pin 1 = servo return, connected to a parallel bank to GND:
  `1 Ω || 2.2 Ω || 4.7 Ω || 10 Ω = 0.5658312356 Ω`
- the top of the bank also connects through a **1 kΩ series resistor** to `CS_n`.

There is **no amplifier, no offset bias and no ADC input capacitor** in the
schematic. The voltage at the ADC is therefore positive for servo current:

```text
V_cs = I_servo × R_bank
I_servo = V_cs / R_bank
```

The 1 kΩ resistor feeds the high-impedance ADC input and is not part of the
sense conversion. No ADC loading current is modelled.

### ADC conversion

- 12-bit resolution (`0..4095`), Arduino-ESP32 attenuation `ADC_6db`.
- Nominal full scale **1.9 V** (`[DOC]` ESP32-C6 datasheet, ATTEN2 range
  0..1900 mV). `[TODO]` measure the real full-scale count against a bench
  supply and adjust `kAdcFullScaleVolts` or per-channel gain/offset.
- `V_cs = raw_adc / 4095 × 1.9 V × gain + offset`, with `gain = 1.0` and
  `offset = 0.0` placeholders.
- `I = V_cs / 0.5658312356 Ω`.

### Safety limits from the shunt bank

- The 1 Ω resistor is assumed 0.25 W. The bank is only good to about **0.88 A**
  total (`sqrt(0.25 W / 1 Ω)` in the 1 Ω leg). `[TODO]` verify resistor power
  rating and temperature rise.
- Per-finger overcurrent limits are therefore conservative placeholders:
  Thumb/Index/Middle 0.70 A, Ring 0.65 A, Little 0.60 A.
- Current monitoring is a **contact/load estimate**, not calibrated Newtons.
  `estimated_force_n` stays `null` until an external force calibration is
  supplied (`CALIBRATE set_force_calibration`).
- Overcurrent never increases servo effort. It latches a fault, stops the
  affected finger, holds its output attached and leaves the other fingers
  working.

### Power warning

The schematic shows the servo 5 V rail on the USB/5 V net. Five servos on USB
VBUS can brown out the controller. `[TODO]` verify the 5 V supply capacity and
use a separate servo supply with a common ground if needed. The firmware has
no hardware power switch; "disable"/"relax" only stop PWM output.

## PWM / servo output

- Default 50 Hz, 14-bit LEDC resolution (1.22 µs per tick at 50 Hz).
- Default pulse range 500–2500 µs — **placeholder**, not a measured servo
  datasheet value. Each finger config can override frequency, resolution,
  min/max pulse and mechanical limits.
- Boot state is `SAFE`: all fingers disabled and relaxed, no PWM until enabled.

## Per-finger placeholder configuration

Firmware copies: `firmware/src/config/finger_1.h` … `finger_5.h`.
Shared copy for simulator/dashboard/vision: `shared/finger_config.yaml`.

| Finger | Servo | Open° | Closed° | Limits° | Warn A | Max A | Contact ΔA |
|---|---|---|---|---|---|---|---|
| Thumb | GPIO9 | 150 | 35 | 0–180 | 0.50 | 0.70 | 0.040 |
| Index | GPIO15 | 160 | 25 | 0–180 | 0.50 | 0.70 | 0.035 |
| Middle | GPIO16 | 160 | 20 | 0–180 | 0.50 | 0.70 | 0.035 |
| Ring | GPIO0 | 155 | 30 | 0–180 | 0.45 | 0.65 | 0.035 |
| Little | GPIO7 | 150 | 35 | 0–180 | 0.40 | 0.60 | 0.030 |

All mechanical values, pulse limits, current thresholds and ADC calibration
are **placeholders** because the CAD image has no dimensions. Calibrate on the
real assembly.

## Unresolved items

- Servo pulse limits and real mechanical limits/open/closed angles.
- ADC full-scale voltage, zero-current offset and per-channel gain.
- Shunt resistor power rating and temperature rise.
- 5 V servo supply capacity and brown-out behavior.
- Real URDF dimensions and joint axes (placeholder URDF only).
- Whether the external LED on GPIO23 is populated and its polarity.
