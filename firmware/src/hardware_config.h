// hardware_config.h
// Central hardware description for the modular robotic hand controller.
//
// EVIDENCE LEVEL
//   [SCH]  Read directly from "WhatsApp Image 2026-12-16 at 11.41.07 PM.jpeg".
//   [DOC]  Read from the PCB Cupid Glyph C6 / Espressif ESP32-C6 documentation.
//   [TODO] Must be measured or verified on the real board before relying on it.
//
// CONTROLLER IDENTIFIED FROM SCHEMATIC
//   Symbol U1 is "GLYPH C6" (value line "GD002-Glyph-C6"). PCB Cupid Glyph C6 is
//   an ESP32-C6-MINI-1-N4 board: single-core RISC-V, 160 MHz, 4 MB flash,
//   Wi-Fi 6 / BLE, 12-bit ADC on GPIO0..GPIO6, LEDC PWM on the GPIO matrix.
//
// SCHEMATIC NET -> BOARD ALIAS -> ESP32-C6 GPIO          [SCH][DOC]
//   Servo_1  -> D9   -> GPIO9    (also the board BOOT strapping pin)
//   Servo_2  -> D15  -> GPIO15   (strapping pin, JTAG source select)
//   Servo_3  -> TX   -> GPIO16   (UART0 TX is NOT used by firmware; USB CDC is)
//   Servo_4  -> A0   -> GPIO0
//   Servo_5  -> D7   -> GPIO7
//   CS_1     -> A3   -> GPIO3    (ADC1_CH3)
//   CS_2     -> SDA  -> GPIO4    (ADC1_CH4, strapping pin)
//   CS_3     -> SCL  -> GPIO5    (ADC1_CH5, strapping pin)
//   CS_4     -> A2   -> GPIO2    (ADC1_CH2)
//   CS_5     -> A1   -> GPIO1    (ADC1_CH1)
//   I1       -> D8   -> GPIO8    (strapping pin; external 4.7k pull-up)
//   I2       -> D6   -> GPIO6
//   I3       -> RX   -> GPIO17   (UART0 RX is NOT used by firmware)
//   I4       -> D18  -> GPIO18
//   I5       -> D14  -> GPIO14
//   LED      -> MI   -> GPIO23   (external LED net; NOT the on-board LED)
//   SDA/SCL pin names are consumed by CS_2/CS_3. No I2C bus is available.
//
// Do not edit the net list here without also updating docs/hardware_mapping.md.

#pragma once

#include <stdint.h>

#ifndef HAND_FIRMWARE_VERSION
#define HAND_FIRMWARE_VERSION "1.0.0"
#endif

#ifndef HAND_SIMULATED
#define HAND_SIMULATED 0
#endif

namespace hw {

// ---------------------------------------------------------------------------
// MCU / board identification
// ---------------------------------------------------------------------------
constexpr const char* kMcu = "Espressif ESP32-C6 (ESP32-C6-MINI-1-N4)";
constexpr const char* kBoard = "PCB Cupid Glyph C6 (GD002)";
constexpr const char* kBoardRevision = "Schematic1 / Board1 / Page1 (image revision not stated)";
constexpr uint32_t kCpuFrequencyHz = 160000000UL;
constexpr uint8_t kAdcUnit = 1;  // ESP32-C6 has ADC1 only.

// ---------------------------------------------------------------------------
// Pin map (centralized so control code never hard-codes a GPIO)
// ---------------------------------------------------------------------------
constexpr uint8_t kFingerCount = 5;

constexpr int8_t kServoGpio[kFingerCount] = {
    9,   // Servo_1 -> D9  -> GPIO9
    15,  // Servo_2 -> D15 -> GPIO15
    16,  // Servo_3 -> TX  -> GPIO16
    0,   // Servo_4 -> A0  -> GPIO0
    7,   // Servo_5 -> D7  -> GPIO7
};

constexpr int8_t kCurrentSenseGpio[kFingerCount] = {
    3,  // CS_1 -> A3  -> GPIO3 (ADC1_CH3)
    4,  // CS_2 -> SDA -> GPIO4 (ADC1_CH4)
    5,  // CS_3 -> SCL -> GPIO5 (ADC1_CH5)
    2,  // CS_4 -> A2  -> GPIO2 (ADC1_CH2)
    1,  // CS_5 -> A1  -> GPIO1 (ADC1_CH1)
};

constexpr int8_t kInputGpio[kFingerCount] = {
    8,   // I1 -> D8  -> GPIO8
    6,   // I2 -> D6  -> GPIO6
    17,  // I3 -> RX  -> GPIO17
    18,  // I4 -> D18 -> GPIO18
    14,  // I5 -> D14 -> GPIO14
};

// External LED net, wired to the U1 pin named "MI" (GPIO23) in the schematic.
// NOTE [SCH]: the Glyph C6 on-board LED is GPIO14, which is I5 on this PCB.
// Do not drive GPIO14 as an LED.
constexpr int8_t kLedGpio = 23;

// No I2C bus is available: GPIO4/GPIO5 (SDA/SCL) are CS_2/CS_3.
constexpr int8_t kI2cSdaGpio = -1;
constexpr int8_t kI2cSclGpio = -1;
constexpr bool kI2cAvailable = false;

// ---------------------------------------------------------------------------
// PWM (servo) defaults. Every finger can override all four values.
// ---------------------------------------------------------------------------
constexpr uint32_t kDefaultPwmFrequencyHz = 50;
constexpr uint8_t kDefaultPwmResolutionBits = 14;  // 50 Hz timer => 1.22 us/tick
constexpr uint32_t kDefaultPulseMinUs = 500;
constexpr uint32_t kDefaultPulseMaxUs = 2500;
// Default pulse limits in the configs are conservative placeholders (TODO),
// not measured servo datasheet values.

// ---------------------------------------------------------------------------
// ADC
// ---------------------------------------------------------------------------
constexpr uint8_t kAdcResolutionBits = 12;
constexpr uint16_t kAdcMaxCount = (1u << kAdcResolutionBits) - 1u;  // 4095
// Arduino-ESP32 attenuation enum used by hal_esp32.cpp: ADC_6db.
// [DOC] ESP32-C6 datasheet Table 5-6: ATTEN2 (6 dB) effective range 0..1900 mV.
// [TODO] Measure the actual full-scale count against a bench supply; replace
// kAdcFullScaleVolts below (or use per-channel offset/gain in finger configs).
constexpr float kAdcAttenuationDb = 6.0f;
constexpr float kAdcFullScaleVolts = 1.9f;

// ---------------------------------------------------------------------------
// Low-side current sensing topology. [SCH]
//
// Each servo header has:
//   pin 3 = servo signal
//   pin 2 = +5V
//   pin 1 = servo return, connected to a parallel bank to GND:
//           1 ohm || 2.2 ohm || 4.7 ohm || 10 ohm = 0.565831 ohm
//           (1/R = 1/1 + 1/2.2 + 1/4.7 + 1/10)
//   The top of the bank also connects through a 1 kohm series resistor to CS_n.
//
// There is NO amplifier, NO offset bias and NO ADC input capacitor shown.
// The CS voltage is therefore positive for servo current and approximately:
//   V_cs = I_servo * R_bank
//   I_servo = V_cs / R_bank
// The 1 kohm resistor only feeds the high-impedance ADC input; it is not part
// of the sense conversion. No ADC loading current is modelled.
//
// Safety notes:
//   * The servo return sits above GND by I*R_bank. Do not tie the servo return
//     to GND elsewhere or the sense bank is bypassed.
//   * With a 0.25 W 1 ohm resistor, the bank is only good to ~0.88 A total.
//     The per-finger configs therefore start with <=0.70 A overcurrent limits.
//     [TODO] Verify resistor power rating and temperature rise.
//   * The schematic shows the servo 5V rail on the USB/5V net. Five servos on
//     USB VBUS can brown out the board. [TODO] Verify the 5V supply capacity
//     and add a separate servo supply with a common ground if needed.
// ---------------------------------------------------------------------------
constexpr float kShuntBankOhms = 1.0f / (1.0f / 1.0f + 1.0f / 2.2f + 1.0f / 4.7f + 1.0f / 10.0f);
constexpr float kCsSeriesOhms = 1000.0f;
constexpr float kCurrentVoltageGain = 1.0f;  // V/V; no amplifier in schematic [SCH]
constexpr float kCurrentVoltageOffsetVolts = 0.0f;  // [TODO] measure at zero current

// ---------------------------------------------------------------------------
// Communication
// ---------------------------------------------------------------------------
constexpr uint32_t kSerialBaud = 115200;
constexpr uint16_t kTcpServerPort = 8765;
constexpr uint32_t kTelemetryPeriodMs = 100;
constexpr uint32_t kCameraCommandTimeoutMs = 750;  // camera link watchdog
constexpr uint32_t kHeartbeatTimeoutMs = 2000;     // host heartbeat hint (PING/PONG)

// Compile-time guard against accidental duplicate pin use.
constexpr bool pinsAreDistinct() {
    const int8_t used[16] = {
        kServoGpio[0], kServoGpio[1], kServoGpio[2], kServoGpio[3], kServoGpio[4],
        kCurrentSenseGpio[0], kCurrentSenseGpio[1], kCurrentSenseGpio[2],
        kCurrentSenseGpio[3], kCurrentSenseGpio[4],
        kInputGpio[0], kInputGpio[1], kInputGpio[2], kInputGpio[3], kInputGpio[4],
        kLedGpio};
    for (uint8_t i = 0; i < 16; ++i) {
        if (used[i] < 0) continue;
        for (uint8_t j = i + 1; j < 16; ++j) {
            if (used[i] == used[j]) return false;
        }
    }
    return true;
}
static_assert(pinsAreDistinct(), "Pin map must not assign one GPIO to two functions");

}  // namespace hw
