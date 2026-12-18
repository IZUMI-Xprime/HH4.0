// Modular five-finger robotic hand firmware entry point.
// Target: PCB Cupid Glyph C6 (ESP32-C6-MINI-1-N4), Arduino-ESP32 core 3.x.
//
// Design rules in this file:
//   * loop() never calls delay().
//   * Motion/current control runs on a fixed 100 Hz schedule.
//   * Serial/TCP and telemetry are serviced every loop iteration.
//   * All objects are static: no dynamic allocation in the control path.

#include <Arduino.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

#include "Communication.h"
#include "HandController.h"
#include "finger_config.h"
#include "hal_esp32.h"
#include "hardware_config.h"

// Optional Wi-Fi credentials. Copy secrets.example.h to secrets.h and fill in.
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef HAND_WIFI_SSID
#define HAND_WIFI_SSID ""
#endif
#ifndef HAND_WIFI_PASS
#define HAND_WIFI_PASS ""
#endif

namespace {
constexpr uint32_t kControlPeriodUs = 10000;  // 100 Hz, matches telemetry design
constexpr uint32_t kTaskWatchdogTimeoutS = 5;

HandController g_hand;
BridgeTransport g_transport(hw::kTcpServerPort);
Communication g_comm(g_hand, g_transport);
Esp32PwmOutput g_pwm[hw::kFingerCount];
Esp32AdcInput g_adc;

uint32_t g_last_control_us = 0;
uint32_t g_last_led_ms = 0;
bool g_led_state = false;
bool g_watchdog_ready = false;

void beginWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
    esp_task_wdt_config_t config;
    config.timeout_ms = kTaskWatchdogTimeoutS * 1000;
    config.idle_core_mask = 0;
    config.trigger_panic = true;
    const esp_err_t err = esp_task_wdt_init(&config);
#else
    const esp_err_t err = esp_task_wdt_init(kTaskWatchdogTimeoutS, true);
#endif
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
        if (esp_task_wdt_add(nullptr) == ESP_OK || err == ESP_ERR_INVALID_STATE) {
            g_watchdog_ready = true;
        }
    }
}

void serviceWatchdog() {
    if (g_watchdog_ready) esp_task_wdt_reset();
}

bool anyFingerFault() {
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
        if (g_hand.fingerAvailable(i) && g_hand.finger(i).hasFault()) return true;
    }
    return false;
}

// External LED on GPIO23. It shows coarse controller state without blocking.
void serviceStatusLed(uint32_t now_ms) {
    const bool estop = g_hand.emergencyStopLatched();
    const bool alert = anyFingerFault() || g_hand.cameraLinkLost();
    if (estop) {
        // 5 Hz fast blink
        if (now_ms - g_last_led_ms >= 100) {
            g_last_led_ms = now_ms;
            g_led_state = !g_led_state;
            digitalWrite(hw::kLedGpio, g_led_state ? HIGH : LOW);
        }
    } else if (alert) {
        // 1 Hz blink
        if (now_ms - g_last_led_ms >= 500) {
            g_last_led_ms = now_ms;
            g_led_state = !g_led_state;
            digitalWrite(hw::kLedGpio, g_led_state ? HIGH : LOW);
        }
    } else if (g_hand.mode() == OperatingMode::SAFE) {
        digitalWrite(hw::kLedGpio, LOW);
    } else {
        digitalWrite(hw::kLedGpio, HIGH);
    }
}
}  // namespace

void setup() {
    // Configure USB CDC buffers and Serial before any output.
    g_transport.begin(hw::kSerialBaud, HAND_WIFI_SSID, HAND_WIFI_PASS);

    pinMode(hw::kLedGpio, OUTPUT);
    digitalWrite(hw::kLedGpio, LOW);

    // I1..I5 have external 4.7k pull-ups to 3V3 and switch contacts to GND.
    // Enable internal pull-ups as well so a disconnected finger input reads high.
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
        pinMode(hw::kInputGpio[i], INPUT_PULLUP);
        g_adc.beginPin(static_cast<uint8_t>(hw::kCurrentSenseGpio[i]));
    }

    IPwmOutput* outputs[hw::kFingerCount];
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) outputs[i] = &g_pwm[i];

    // Fingers start DISABLED and the hand starts in SAFE mode. No PWM pulse is
    // generated until an operator selects a mode and enables the fingers.
    const bool all_ok = g_hand.begin(outputs, finger_config::kConfigs);
    (void)all_ok;
    // Debounce initial limit-switch / presence inputs (active-LOW on I1..I5)
    // and auto-detect attached fingers at boot.
    delay(20);
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
        g_hand.setAuxInput(i, digitalRead(hw::kInputGpio[i]) == LOW, 0);
    }
    g_hand.rescanFingers(CommandSource::SYSTEM, 0);

    g_comm.begin(millis());

    beginWatchdog();
    g_last_control_us = micros();
}

void loop() {
    serviceWatchdog();
    const uint32_t now_ms = millis();
    const uint32_t now_us = micros();

    g_transport.service(now_ms);
    g_comm.tick(now_ms);

    // Fixed-rate control step. If loop() is late, dt reflects real elapsed time
    // (capped inside the control core), so trajectories stay time-correct.
    if (static_cast<uint32_t>(now_us - g_last_control_us) >= kControlPeriodUs) {
        float dt_s = static_cast<float>(now_us - g_last_control_us) * 1.0e-6f;
        g_last_control_us = now_us;
        if (dt_s > 0.1f) dt_s = 0.1f;

        static uint32_t last_change_ms[hw::kFingerCount]{};
        static bool raw_last[hw::kFingerCount]{};
        static bool stable_input[hw::kFingerCount]{};
        static bool debounce_init = false;
        if (!debounce_init) {
            for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
                const bool active = digitalRead(hw::kInputGpio[i]) == LOW;
                raw_last[i] = active;
                stable_input[i] = active;
                last_change_ms[i] = now_ms;
            }
            debounce_init = true;
        }
        uint16_t raw_adc[hw::kFingerCount];
        for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
            raw_adc[i] = g_adc.readRaw(static_cast<uint8_t>(hw::kCurrentSenseGpio[i]));
            // Active-low inputs: pressed pulls the net to GND (20 ms software debounce).
            const bool active = digitalRead(hw::kInputGpio[i]) == LOW;
            if (active != raw_last[i]) {
                raw_last[i] = active;
                last_change_ms[i] = now_ms;
            } else if (active != stable_input[i] &&
                       static_cast<uint32_t>(now_ms - last_change_ms[i]) >= 20u) {
                stable_input[i] = active;
            }
            g_hand.setAuxInput(i, stable_input[i], now_ms);
        }
        g_hand.update(dt_s, raw_adc, now_ms);
    }

    serviceStatusLed(now_ms);
}
