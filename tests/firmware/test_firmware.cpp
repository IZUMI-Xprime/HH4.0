// Host-compiled firmware core tests (no Arduino/ESP32 required).
// Build and run with tests/firmware/run_firmware_tests.sh (MinGW g++).
#include <ArduinoJson.h>

#include <cmath>
#include <cstring>
#include <deque>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "Calibration.h"
#include "Communication.h"
#include "CurrentMonitor.h"
#include "FingerController.h"
#include "GestureLibrary.h"
#include "HandController.h"
#include "MotionPlanner.h"
#include "ServoManager.h"
#include "finger_config.h"
#include "hardware_config.h"

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        ++g_checks;                                                              \
        if (!(cond)) {                                                           \
            ++g_failures;                                                        \
            std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << "  " #cond "\n"; \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
    do {                                                                         \
        ++g_checks;                                                              \
        const double _a = static_cast<double>(a);                                \
        const double _b = static_cast<double>(b);                                \
        if (!(std::fabs(_a - _b) <= (tol))) {                                    \
            ++g_failures;                                                        \
            std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << "  " #a "=" << _a \
                      << " vs " #b "=" << _b << " tol=" << (tol) << "\n";       \
        }                                                                        \
    } while (0)

class MockPwmOutput : public IPwmOutput {
  public:
    bool attach(uint8_t pin, uint32_t freq, uint8_t bits) override {
        attach_calls++;
        attached = true;
        last_pin = pin;
        last_freq = freq;
        last_bits = bits;
        return attach_ok;
    }
    bool writePulseUs(uint32_t pulse_us) override {
        write_calls++;
        last_pulse = pulse_us;
        if (!write_ok) return false;
        return true;
    }
    void detach() override {
        detach_calls++;
        attached = false;
    }
    bool isAttached() const override { return attached; }

    bool attach_ok = true;
    bool write_ok = true;
    bool attached = false;
    int attach_calls = 0;
    int write_calls = 0;
    int detach_calls = 0;
    uint8_t last_pin = 0;
    uint32_t last_freq = 0;
    uint8_t last_bits = 0;
    uint32_t last_pulse = 0;
};

class MockTransport : public ITransport {
  public:
    int readLine(char* out, size_t maxLen) override {
        if (inbound.empty()) return 0;
        std::string line = inbound.front();
        inbound.pop_front();
        if (line.size() >= maxLen) return -1;
        std::strncpy(out, line.c_str(), maxLen - 1);
        out[maxLen - 1] = '\0';
        return 1;
    }
    void writeLine(const char* line) override { sent.emplace_back(line ? line : ""); }
    std::deque<std::string> inbound;
    std::vector<std::string> sent;
};

constexpr uint16_t kIdleRaw[5] = {73, 73, 73, 73, 73};

uint16_t rawForAmps(float amps) {
    const float raw = amps * hw::kShuntBankOhms / hw::kAdcFullScaleVolts * 4095.0f;
    if (raw < 0) return 0;
    if (raw > 4095) return 4095;
    return static_cast<uint16_t>(raw + 0.5f);
}

struct Rig {
    MockPwmOutput pwm[5];
    HandController hand;
    uint32_t now_ms = 0;

    bool begin_default() {
        IPwmOutput* outs[5] = {&pwm[0], &pwm[1], &pwm[2], &pwm[3], &pwm[4]};
        return hand.begin(outs, finger_config::kConfigs);
    }

    void update_n(int n, const uint16_t raw[5], float dt = 0.01f) {
        for (int i = 0; i < n; ++i) {
            now_ms += static_cast<uint32_t>(dt * 1000.0f + 0.5f);
            hand.update(dt, raw, now_ms);
        }
    }

    bool settle(float dt = 0.01f, int max_steps = 4000) {
        const uint16_t raw[5] = {kIdleRaw[0], kIdleRaw[1], kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
        for (int i = 0; i < max_steps; ++i) {
            bool moving = false;
            for (uint8_t f = 0; f < 5; ++f) {
                if (hand.fingerAvailable(f) && hand.finger(f).isMoving()) moving = true;
            }
            if (!moving) return true;
            update_n(1, raw, dt);
        }
        return false;
    }
};

bool parseLast(const MockTransport& t, JsonDocument& doc) {
    if (t.sent.empty()) return false;
    DeserializationError err = deserializeJson(doc, t.sent.back());
    return !err && doc.is<JsonObject>();
}

bool anyLineHas(const MockTransport& t, const char* key, const char* value) {
    for (const std::string& line : t.sent) {
        JsonDocument doc;
        if (deserializeJson(doc, line)) continue;
        if (doc[key].is<const char*>() && std::strcmp(doc[key].as<const char*>(), value) == 0) return true;
    }
    return false;
}

const char* responseCode(const MockTransport& t) {
    static std::string code;
    JsonDocument doc;
    code.clear();
    if (!parseLast(t, doc)) return code.c_str();
    const char* c = doc["code"] | "";
    code = c;
    return code.c_str();
}

void test_hardware_config_and_finger_instances() {
    CHECK(std::strcmp(hw::kMcu, "Espressif ESP32-C6 (ESP32-C6-MINI-1-N4)") == 0);
    const int8_t servo[5] = {9, 15, 16, 0, 7};
    const int8_t cs[5] = {3, 4, 5, 2, 1};
    const int8_t inputs[5] = {8, 6, 17, 18, 14};
    for (int i = 0; i < 5; ++i) {
        CHECK(hw::kServoGpio[i] == servo[i]);
        CHECK(hw::kCurrentSenseGpio[i] == cs[i]);
        CHECK(hw::kInputGpio[i] == inputs[i]);
    }
    CHECK(hw::kLedGpio == 23);
    CHECK(!hw::kI2cAvailable);
    CHECK(hw::kAdcResolutionBits == 12);
    CHECK_NEAR(hw::kAdcAttenuationDb, 6.0, 1e-6);
    CHECK_NEAR(hw::kAdcFullScaleVolts, 1.9, 1e-6);
    CHECK_NEAR(hw::kShuntBankOhms, 1.0 / (1.0 + 1.0 / 2.2 + 1.0 / 4.7 + 1.0 / 10.0), 1e-6);
    CHECK_NEAR(hw::kShuntBankOhms, 0.5658312, 1e-6);
    CHECK(hw::pinsAreDistinct());
    CHECK(hw::kCameraCommandTimeoutMs == 750);

    // All five finger instances exist, are valid and have independent channels.
    CHECK(hw::kFingerCount == 5);
    uint8_t bad = 0;
    CHECK(finger_config::validateAll(&bad));
    for (uint8_t i = 0; i < 5; ++i) {
        const FingerConfig& c = finger_config::kConfigs[i];
        CHECK(c.id == i + 1);
        CHECK(c.servo_gpio == static_cast<uint8_t>(servo[i]));
        CHECK(c.current_adc_gpio == static_cast<uint8_t>(cs[i]));
        CHECK(c.input_gpio == static_cast<uint8_t>(inputs[i]));
        CHECK(c.name != nullptr && std::strlen(c.name) > 0);
        CHECK_NEAR(c.shunt_ohms, hw::kShuntBankOhms, 1e-6);
        CHECK(c.min_angle_deg < c.max_angle_deg);
        CHECK_NEAR(c.min_angle_deg, 140.0f, 1e-6);
        CHECK_NEAR(c.max_angle_deg, 180.0f, 1e-6);
        CHECK(c.open_angle_deg >= c.min_angle_deg && c.open_angle_deg <= c.max_angle_deg);
        CHECK(c.closed_angle_deg >= c.min_angle_deg && c.closed_angle_deg <= c.max_angle_deg);
        CHECK(c.max_current_a < 0.88f);  // conservative vs shunt resistor power limit
        CHECK(c.warn_current_a < c.max_current_a);
        CHECK(c.contact_delta_a < c.warn_current_a);
        CHECK(!c.has_force_calibration);
    }
    // Per-finger differences are real, not a shared identical config copy.
    CHECK(finger_config::kConfigs[0].max_speed_deg_s != finger_config::kConfigs[1].max_speed_deg_s);
    CHECK(finger_config::kConfigs[4].max_current_a != finger_config::kConfigs[0].max_current_a);
}

void test_boot_safe_state() {
    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.availableCount() == 5);
    CHECK(rig.hand.mode() == OperatingMode::SAFE);
    CHECK(!rig.hand.emergencyStopLatched());
    for (int i = 0; i < 5; ++i) {
        CHECK(!rig.hand.finger(i).isEnabled());
        CHECK(rig.hand.finger(i).isRelaxed());
        CHECK(!rig.pwm[i].attached);
        CHECK(rig.pwm[i].write_calls == 0);
        CHECK_NEAR(rig.hand.finger(i).getPosition(), rig.hand.config(i)->open_angle_deg, 1e-4);
    }
    CHECK(!rig.hand.setPosition(1, 90.0f, CommandSource::MANUAL, 0).ok());  // SAFE rejects motion
    CHECK(!rig.hand.enableFinger(1, CommandSource::MANUAL).ok());
}

void test_individual_finger_movement() {
    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableFinger(1, CommandSource::MANUAL).ok());
    CHECK(rig.pwm[0].attached);
    CHECK(rig.pwm[0].attach_calls == 1);
    CHECK(rig.pwm[0].last_pin == hw::kServoGpio[0]);
    CHECK(rig.pwm[0].last_freq == rig.hand.config(0)->pwm_frequency_hz);
    CHECK(rig.pwm[0].last_bits == rig.hand.config(0)->pwm_resolution_bits);

    const float start_other = rig.hand.finger(1).getPosition();
    CHECK(rig.hand.setPosition(1, 160.0f, CommandSource::MANUAL, 10).ok());
    const uint16_t raw[5] = {kIdleRaw[0], kIdleRaw[1], kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
    rig.update_n(1, raw);
    const float after_one = rig.hand.finger(0).getPosition();
    CHECK(after_one < rig.hand.config(0)->open_angle_deg);
    CHECK(after_one > 160.0f);  // smooth trajectory, not an instant jump
    CHECK(rig.hand.finger(0).isMoving());

    CHECK(rig.settle());
    CHECK_NEAR(rig.hand.finger(0).getPosition(), 160.0f, 1e-3);
    CHECK_NEAR(rig.hand.finger(0).getTarget(), 160.0f, 1e-4);
    CHECK_NEAR(rig.hand.finger(1).getPosition(), start_other, 1e-4);
    CHECK(!rig.hand.finger(1).isEnabled());
    CHECK(rig.pwm[1].write_calls == 0);
    CHECK(rig.pwm[0].last_pulse == ServoManager::angleToPulseUs(*rig.hand.config(0), 160.0f));

    // Disabling one finger stops it without disturbing an active neighbour.
    CHECK(rig.hand.enableFinger(2, CommandSource::MANUAL).ok());
    CHECK(rig.hand.setPosition(1, 175.0f, CommandSource::MANUAL, 2000).ok());
    CHECK(rig.hand.setPosition(2, 145.0f, CommandSource::MANUAL, 2000).ok());
    rig.update_n(3, raw);
    CHECK(rig.hand.disableFinger(1, CommandSource::MANUAL).ok());
    const float stopped_at = rig.hand.finger(0).getPosition();
    CHECK(rig.settle());
    CHECK_NEAR(rig.hand.finger(0).getPosition(), stopped_at, 1e-4);
    CHECK_NEAR(rig.hand.finger(1).getPosition(), 145.0f, 1e-3);
    CHECK(rig.hand.finger(0).getStatus().target_position == stopped_at);
}

void test_five_finger_simultaneous() {
    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableAll(CommandSource::MANUAL).ok());
    for (int i = 0; i < 5; ++i) CHECK(rig.pwm[i].attached);
    const float targets[5] = {150.0f, 155.0f, 160.0f, 150.0f, 155.0f};
    const OpResult r = rig.hand.setPositions(targets, CommandSource::MANUAL, 10);
    CHECK(r.ok());
    CHECK_NEAR(r.value, 5.0f, 1e-6);
    const uint16_t raw[5] = {kIdleRaw[0], kIdleRaw[1], kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
    rig.update_n(2, raw);
    for (int i = 0; i < 5; ++i) {
        CHECK(rig.hand.finger(i).isMoving());
        CHECK(rig.hand.finger(i).getPosition() < rig.hand.config(i)->open_angle_deg);
    }
    CHECK(rig.settle());
    for (int i = 0; i < 5; ++i) {
        CHECK_NEAR(rig.hand.finger(i).getTarget(), targets[i], 1e-4);
        CHECK_NEAR(rig.hand.finger(i).getPosition(), targets[i], 1e-3);
        CHECK(rig.pwm[i].last_pulse == ServoManager::angleToPulseUs(*rig.hand.config(i), targets[i]));
    }
    // One invalid element rejects the whole SET_POSITIONS request.
    const float bad_targets[5] = {150.0f, 150.0f, 900.0f, 150.0f, 150.0f};
    const OpResult bad = rig.hand.setPositions(bad_targets, CommandSource::MANUAL, 50000);
    CHECK(!bad.ok());
    CHECK(bad.code == ResultCode::OUT_OF_RANGE);
    for (int i = 0; i < 5; ++i) CHECK_NEAR(rig.hand.finger(i).getTarget(), targets[i], 1e-4);
    // OPEN/CLOSE all.
    CHECK(rig.hand.closeAll(CommandSource::MANUAL, 51000).ok());
    CHECK(rig.settle());
    for (int i = 0; i < 5; ++i) CHECK_NEAR(rig.hand.finger(i).getTarget(), rig.hand.config(i)->closed_angle_deg, 1e-4);
    CHECK(rig.hand.openAll(CommandSource::MANUAL, 90000).ok());
    CHECK(rig.settle());
    for (int i = 0; i < 5; ++i) CHECK_NEAR(rig.hand.finger(i).getTarget(), rig.hand.config(i)->open_angle_deg, 1e-4);
}

void test_jog_controls() {
    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableFinger(1, CommandSource::MANUAL).ok());
    CHECK(rig.hand.setPosition(1, 150.0f, CommandSource::MANUAL, 1).ok());
    CHECK(rig.settle());
    CHECK(rig.hand.setSpeed(1, 50.0f, 300.0f, 1500.0f, true, true, CommandSource::MANUAL).ok());
    float expected = 150.0f;
    for (float inc : {0.5f, 1.0f, 2.0f, 5.0f, 10.0f}) {
        const OpResult r = rig.hand.jog(1, inc, CommandSource::MANUAL, 5000);
        expected += inc;
        CHECK(r.ok());
        CHECK_NEAR(r.value, expected, 1e-4);
        CHECK_NEAR(rig.hand.finger(0).getTarget(), expected, 1e-4);
    }
    for (float inc : {-0.5f, -1.0f, -2.0f, -5.0f, -10.0f}) {
        const OpResult r = rig.hand.jog(1, inc, CommandSource::MANUAL, 6000);
        expected += inc;
        CHECK(r.ok());
        CHECK_NEAR(r.value, expected, 1e-4);
    }
    // Jog clamps at the calibrated limits rather than faulting.
    const float hi = rig.hand.config(0)->max_angle_deg;
    const float lo = rig.hand.config(0)->min_angle_deg;
    OpResult rh = rig.hand.jog(1, 180.0f, CommandSource::MANUAL, 7000);
    CHECK(rh.ok());
    CHECK_NEAR(rh.value, hi, 1e-4);
    CHECK_NEAR(rig.hand.finger(0).getTarget(), hi, 1e-4);
    OpResult rl = rig.hand.jog(1, -180.0f, CommandSource::MANUAL, 7100);
    CHECK(rl.ok());
    CHECK_NEAR(rl.value, lo, 1e-4);
    CHECK_NEAR(rig.hand.finger(0).getTarget(), lo, 1e-4);
    // Invalid delta / finger / disabled finger.
    CHECK(rig.hand.jog(1, 200.0f, CommandSource::MANUAL, 7200).code == ResultCode::OUT_OF_RANGE);
    CHECK(rig.hand.jog(1, std::numeric_limits<float>::quiet_NaN(), CommandSource::MANUAL, 7300).code ==
          ResultCode::INVALID_ARGUMENT);
    CHECK(rig.hand.jog(9, 1.0f, CommandSource::MANUAL, 7400).code == ResultCode::UNKNOWN_FINGER);
    CHECK(rig.hand.jog(2, 1.0f, CommandSource::MANUAL, 7500).code == ResultCode::DISABLED_STATE);
    // Jog motion follows the trajectory planner.
    CHECK(rig.hand.setPosition(1, 160.0f, CommandSource::MANUAL, 8000).ok());
    CHECK(rig.settle());
    CHECK(rig.hand.jog(1, 2.0f, CommandSource::MANUAL, 9000).ok());
    const uint16_t raw[5] = {kIdleRaw[0], kIdleRaw[1], kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
    rig.update_n(1, raw);
    CHECK(rig.hand.finger(0).getPosition() > 160.0f && rig.hand.finger(0).getPosition() < 162.0f);
    CHECK(rig.settle());
    CHECK_NEAR(rig.hand.finger(0).getPosition(), 162.0f, 1e-3);
}

void test_servo_calibration_and_pwm() {
    // PWM mapping uses each finger's own config.
    const FingerConfig& c1 = finger_config::kConfigs[0];
    CHECK(ServoManager::angleToPulseUs(c1, 0.0f) == c1.pwm_pulse_min_us);
    CHECK(ServoManager::angleToPulseUs(c1, 180.0f) == c1.pwm_pulse_max_us);
    CHECK_NEAR(ServoManager::angleToPulseUs(c1, 90.0f), 1500, 1);
    CHECK(ServoManager::angleToPulseUs(c1, -50.0f) == c1.pwm_pulse_min_us);
    CHECK(ServoManager::angleToPulseUs(c1, 250.0f) == c1.pwm_pulse_max_us);
    FingerConfig inverted = c1;
    inverted.servo_inverted = true;
    CHECK(ServoManager::angleToPulseUs(inverted, 0.0f) == c1.pwm_pulse_max_us);
    CHECK(ServoManager::angleToPulseUs(inverted, 180.0f) == c1.pwm_pulse_min_us);
    CHECK(ServoManager::pulseToDuty(1500, 50, 14) == 1229);
    FingerConfig custom = c1;
    custom.pwm_frequency_hz = 333;
    custom.pwm_resolution_bits = 12;
    custom.pwm_pulse_min_us = 600;
    custom.pwm_pulse_max_us = 2400;
    CHECK(custom.pwm_pulse_min_us != c1.pwm_pulse_min_us);

    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableFinger(1, CommandSource::MANUAL).ok());
    CHECK(rig.hand.setPosition(1, 170.0f, CommandSource::MANUAL, 1).ok());
    CHECK(rig.settle());
    // Calibration commands are rejected outside CALIBRATION mode.
    CHECK(rig.hand.calibrateOpen(1, CommandSource::MANUAL).code == ResultCode::WRONG_MODE);
    CHECK(rig.hand.setMode(OperatingMode::CALIBRATION, CommandSource::MANUAL, 10000).ok());
    CHECK(rig.hand.calibrateOpen(1, CommandSource::MANUAL).ok());
    CHECK(!rig.hand.finger(0).getStatus().calibrated);
    CHECK(rig.hand.calibrateLimits(1, 140.0f, 180.0f, CommandSource::MANUAL).ok());
    OpResult bad_limits = rig.hand.calibrateLimits(1, 180.0f, 140.0f, CommandSource::MANUAL);
    CHECK(bad_limits.code == ResultCode::LIMIT_VIOLATION);
    CHECK(rig.hand.setPosition(1, 145.0f, CommandSource::MANUAL, 11000).ok());
    CHECK(rig.settle());
    CHECK(rig.hand.calibrateClosed(1, CommandSource::MANUAL).ok());
    FingerStatus st = rig.hand.finger(0).getStatus();
    CHECK(st.calibrated);
    CHECK(st.open_calibrated && st.closed_calibrated);
    CHECK_NEAR(rig.hand.config(0)->open_angle_deg, 170.0f, 1e-3);
    CHECK_NEAR(rig.hand.config(0)->closed_angle_deg, 145.0f, 1e-3);
    // Restore original calibration limits so later tests are unaffected.
    CHECK(rig.hand.calibrateLimits(1, 140.0f, 180.0f, CommandSource::MANUAL).ok());
    // Current baseline calibration in CALIBRATION mode.
    CHECK(rig.hand.calibrateCurrentBaseline(1, CommandSource::MANUAL).ok());
    CHECK(rig.hand.finger(0).getStatus().baseline_calibrated);
    // Force calibration interface: no Newtons before calibration.
    CHECK(std::isnan(rig.hand.finger(0).getStatus().force_n));
    CHECK(!rig.hand.finger(0).getStatus().force_calibrated);
    CHECK(rig.hand.setForceCalibration(1, 2.5f, 0.0f, CommandSource::MANUAL).ok());
    CHECK(rig.hand.finger(0).getStatus().force_calibrated);
    CHECK(std::isfinite(rig.hand.finger(0).getStatus().force_n));
    CHECK(rig.hand.clearForceCalibration(1, CommandSource::MANUAL).ok());
    CHECK(!rig.hand.finger(0).getStatus().force_calibrated);
    CHECK(std::isnan(rig.hand.finger(0).getStatus().force_n));
}

void test_current_conversion_and_filtering() {
    CurrentMonitor mon;
    mon.configure(finger_config::kConfigs[0]);
    CHECK(mon.rawAdc() == 0);
    CHECK_NEAR(mon.rawToVoltage(4095), 1.9f, 1e-5);
    CHECK_NEAR(mon.rawToVoltage(2048), 1.9f * 2048.0f / 4095.0f, 1e-5);
    CHECK_NEAR(mon.rawToCurrent(2048), (1.9f * 2048.0f / 4095.0f) / hw::kShuntBankOhms, 1e-4);
    CHECK_NEAR(mon.rawToVoltage(5000), 1.9f, 1e-5);  // clamped
    CHECK_NEAR(mon.rawToVoltage(0), 0.0f, 1e-6);
    // Gain/offset calibration hooks (zero by default from the schematic).
    FingerConfig calibrated = finger_config::kConfigs[0];
    calibrated.voltage_gain = 2.0f;
    calibrated.voltage_offset_v = 0.1f;
    CurrentMonitor mon2;
    mon2.configure(calibrated);
    CHECK_NEAR(mon2.rawToVoltage(0), 0.1f, 1e-6);
    CHECK_NEAR(mon2.rawToVoltage(2048), 2.0f * 1.9f * 2048.0f / 4095.0f + 0.1f, 1e-5);

    // Filtering: an impulse is rejected by the median + average + EMA chain.
    CurrentMonitor filt;
    filt.configure(finger_config::kConfigs[0]);  // median 3, avg 4, alpha 0.35
    for (int i = 0; i < 20; ++i) filt.update(300, 0.01f, false, 0);
    const float steady_current = filt.current();
    const uint16_t spike_raw = 3000;
    filt.update(spike_raw, 0.01f, false, 0);
    CHECK(filt.rawAdc() == spike_raw);
    CHECK(filt.filteredAdc() < 1000.0f);  // median rejects the single-sample spike
    CHECK(filt.current() < steady_current * 1.5f);
    // A sustained higher input converges smoothly toward its true value.
    for (int i = 0; i < 400; ++i) filt.update(rawForAmps(0.25f), 0.01f, true, 0);
    CHECK_NEAR(filt.current(), 0.25f, 0.015f);
    CHECK(filt.peakCurrent() >= filt.current());
    CHECK_NEAR(filt.shuntVoltage(), filt.current() * hw::kShuntBankOhms, 0.002f);
    // Filter state is bounded and never negative.
    CHECK(filt.filteredAdc() >= 0.0f && filt.filteredAdc() <= 4095.0f);
    CHECK(filt.current() >= 0.0f);
    // Window size independence: another finger's config works the same way.
    CurrentMonitor little;
    little.configure(finger_config::kConfigs[4]);
    for (int i = 0; i < 300; ++i) little.update(rawForAmps(0.2f), 0.01f, true, 0);
    CHECK_NEAR(little.current(), 0.2f, 0.015f);
}

void test_contact_detection() {
    CurrentMonitor mon;
    mon.configure(finger_config::kConfigs[0]);  // delta 0.040, hold 60 ms, hysteresis 0.35
    for (int i = 0; i < 80; ++i) mon.update(kIdleRaw[0], 0.01f, false, 0);
    mon.resetBaselineToCurrent();
    const float baseline = mon.baselineCurrent();
    CHECK(mon.baselineCalibrated());
    CHECK(!mon.contactDetected());

    // Below-threshold rise does not trigger contact.
    for (int i = 0; i < 200; ++i) mon.update(rawForAmps(0.09f), 0.01f, true, 0);
    CHECK(!mon.contactDetected());
    CHECK(mon.deviation() > 0.0f);

    // Short spike shorter than contact_hold_ms must not latch contact.
    for (int i = 0; i < 3; ++i) mon.update(rawForAmps(0.25f), 0.01f, true, 0);
    CHECK(!mon.contactDetected());
    for (int i = 0; i < 40; ++i) mon.update(kIdleRaw[0], 0.01f, true, 0);
    CHECK(!mon.contactDetected());

    // Sustained contact rise: filtered current should settle near 0.25 A and
    // deviation should exceed contact_delta. Feed enough samples for the filter.
    const uint16_t contact_raw = rawForAmps(0.25f);
    bool detected = false;
    for (int i = 0; i < 120; ++i) {
        mon.update(contact_raw, 0.01f, true, 0);
        if (mon.contactDetected()) {
            detected = true;
            CHECK(mon.current() - baseline > 0.035f);
            CHECK(mon.loadLevel() >= 0.0f && mon.loadLevel() <= 1.0f);
            break;
        }
    }
    CHECK(detected);
    // Hysteresis: release threshold = 0.04 * (1 - 0.35) = 0.026 A. A partial
    // drop to ~0.09 A stays in contact; dropping to idle releases it.
    for (int i = 0; i < 40; ++i) mon.update(rawForAmps(0.09f), 0.01f, true, 0);
    CHECK(mon.contactDetected());
    bool released = false;
    for (int i = 0; i < 120; ++i) {
        mon.update(kIdleRaw[0], 0.01f, true, 0);
        if (!mon.contactDetected()) {
            released = true;
            break;
        }
    }
    CHECK(released);
    // Per-finger thresholds differ.
    CurrentMonitor little;
    little.configure(finger_config::kConfigs[4]);
    CHECK_NEAR(little.warnCurrent(), finger_config::kConfigs[4].warn_current_a, 1e-6);
    little.setCurrentLimitScale(0.6f);
    CHECK_NEAR(little.warnCurrent(), finger_config::kConfigs[4].warn_current_a * 0.6f, 1e-5);
    CHECK_NEAR(little.maxCurrent(), finger_config::kConfigs[4].max_current_a * 0.6f, 1e-5);
}

void test_overcurrent_protection_and_isolation() {
    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableAll(CommandSource::MANUAL).ok());
    float targets[5] = {150.0f, 155.0f, 150.0f, 155.0f, 155.0f};
    CHECK(rig.hand.setPositions(targets, CommandSource::MANUAL, 10).ok());
    const float max_before = rig.hand.finger(1).getMaxCurrent();

    // Inject a sustained severe overload on finger 2 (index) only.
    uint16_t raw[5] = {kIdleRaw[0], rawForAmps(1.2f), kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
    bool saw_warning = false;
    bool saw_fault = false;
    bool fault_event = false;
    for (int i = 0; i < 120; ++i) {
        rig.update_n(1, raw);
        const FingerStatus s2 = rig.hand.finger(1).getStatus();
        if (s2.warning) saw_warning = true;
        if (s2.fault) {
            saw_fault = true;
            break;
        }
    }
    CHECK(saw_warning);
    CHECK(saw_fault);
    HandEvent ev;
    while (rig.hand.popEvent(ev)) {
        if (ev.type == HandEventType::FINGER_FAULT && ev.finger == 2) fault_event = true;
    }
    CHECK(fault_event);
    const FingerStatus faulted = rig.hand.finger(1).getStatus();
    CHECK(faulted.fault);
    CHECK(!faulted.enabled);
    CHECK(!rig.hand.finger(1).isMoving());
    CHECK(rig.pwm[1].detach_calls == 0);  // never removes servo power/output abruptly
    CHECK(rig.pwm[1].attached);
    // No automatic effort increase: the protection threshold is unchanged.
    CHECK_NEAR(rig.hand.finger(1).getMaxCurrent(), max_before, 1e-6);

    // The other four fingers keep moving and reach their targets.
    raw[1] = kIdleRaw[1];
    for (int i = 0; i < 3000; ++i) {
        rig.update_n(1, raw);
        if (!rig.hand.finger(0).isMoving() && !rig.hand.finger(2).isMoving() &&
            !rig.hand.finger(3).isMoving() && !rig.hand.finger(4).isMoving()) {
            break;
        }
    }
    CHECK_NEAR(rig.hand.finger(0).getPosition(), targets[0], 1e-2);
    CHECK_NEAR(rig.hand.finger(2).getPosition(), targets[2], 1e-2);
    CHECK_NEAR(rig.hand.finger(3).getPosition(), targets[3], 1e-2);
    CHECK_NEAR(rig.hand.finger(4).getPosition(), targets[4], 1e-2);
    // Faulted finger ignores motion until reset + explicit re-enable.
    CHECK(rig.hand.setPosition(2, 150.0f, CommandSource::MANUAL, rig.now_ms).code == ResultCode::FAULT_ACTIVE);

    // Reset is refused while the overload is still present.
    raw[1] = rawForAmps(1.0f);
    for (int i = 0; i < 5; ++i) rig.update_n(1, raw);
    CHECK(rig.hand.resetFaultFinger(2, CommandSource::MANUAL).code == ResultCode::FAULT_ACTIVE);
    // Let the current fall back below warning, then reset.
    raw[1] = kIdleRaw[1];
    for (int i = 0; i < 300; ++i) rig.update_n(1, raw);
    CHECK(rig.hand.resetFaultFinger(2, CommandSource::MANUAL).ok());
    CHECK(!rig.hand.finger(1).hasFault());
    CHECK(!rig.hand.finger(1).isEnabled());  // explicit re-enable required
    CHECK(rig.hand.enableFinger(2, CommandSource::MANUAL).ok());
    CHECK(rig.hand.setPosition(2, 150.0f, CommandSource::MANUAL, rig.now_ms).ok());

    // Grip profiles only lower current protection thresholds and speed.
    Rig gentle;
    CHECK(gentle.begin_default());
    CHECK(gentle.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(gentle.hand.enableAll(CommandSource::MANUAL).ok());
    const float normal_max = gentle.hand.finger(0).getMaxCurrent();
    const float normal_speed = gentle.hand.finger(0).getSpeedLimit();
    CHECK(gentle.hand.setGripProfile(0, GripProfile::GENTLE, CommandSource::MANUAL).ok());
    CHECK(gentle.hand.finger(0).getMaxCurrent() < normal_max);
    CHECK(gentle.hand.finger(0).getSpeedLimit() < normal_speed);
    CHECK(gentle.hand.setGripProfile(0, GripProfile::FIRM, CommandSource::MANUAL).ok());
    CHECK(gentle.hand.finger(0).getMaxCurrent() > normal_max);
    CHECK(gentle.hand.finger(0).getMaxCurrent() <= finger_config::kConfigs[0].max_current_a + 1e-6f);
    CHECK(gentle.hand.setGripProfile(0, GripProfile::NORMAL, CommandSource::MANUAL).ok());
}

void test_motion_profiles_and_control_priority() {
    // Direct planner checks.
    MotionPlanner linear;
    linear.configure(0.0f, 30.0f, 100.0f, 1000.0f, MotionProfile::LINEAR);
    linear.setTarget(60.0f);
    float prev = 0.0f;
    for (int i = 0; i < 100; ++i) {
        const float p = linear.update(0.01f);
        CHECK(p >= prev - 1e-5f);
        CHECK(p - prev <= 30.0f * 0.01f + 1e-4f);
        prev = p;
    }
    CHECK_NEAR(linear.position(), 30.0f, 1e-3);

    MotionPlanner trap;
    trap.configure(0.0f, 80.0f, 200.0f, 1000.0f, MotionProfile::TRAPEZOID);
    trap.setTarget(50.0f);
    prev = 0.0f;
    float max_step = 0.0f;
    for (int i = 0; i < 2000; ++i) {
        const float p = trap.update(0.01f);
        CHECK(p >= prev - 1e-5f);
        CHECK(p <= 50.0f + 1e-4f);  // no overshoot
        max_step = std::fmax(max_step, p - prev);
        prev = p;
    }
    CHECK_NEAR(trap.position(), 50.0f, 1e-3);
    CHECK(!trap.isMoving());
    CHECK(max_step < 80.0f * 0.01f + 1e-3f);  // respect speed limit

    MotionPlanner scurve;
    scurve.configure(0.0f, 80.0f, 200.0f, 800.0f, MotionProfile::SCURVE);
    scurve.setTarget(50.0f);
    prev = 0.0f;
    float first_step = -1.0f;
    float max_sc_step = 0.0f;
    for (int i = 0; i < 4000; ++i) {
        const float p = scurve.update(0.01f);
        CHECK(p >= prev - 1e-4f);
        CHECK(p <= 50.0f + 1e-3f);
        if (first_step < 0.0f) first_step = p - prev;
        max_sc_step = std::fmax(max_sc_step, p - prev);
        prev = p;
    }
    CHECK_NEAR(scurve.position(), 50.0f, 1e-3);
    CHECK(first_step >= 0.0f && first_step < 80.0f * 0.01f);  // soft start
    CHECK(max_sc_step <= 80.0f * 0.01f + 1e-3f);

    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableFinger(1, CommandSource::MANUAL).ok());
    CHECK(rig.hand.setProfile(1, MotionProfile::SCURVE, CommandSource::MANUAL).ok());
    CHECK(rig.hand.finger(0).getProfile() == MotionProfile::SCURVE);
    CHECK(rig.hand.setSpeed(1, 60.0f, 200.0f, 900.0f, true, true, CommandSource::MANUAL).ok());
    CHECK_NEAR(rig.hand.finger(0).getSpeedLimit(), 60.0f * 0.8f, 1e-4);  // NORMAL grip scale
    // Invalid speed above configured max, and mismatched accel/jerk flags via controller.
    CHECK(rig.hand.setSpeed(1, 9999.0f, 0, 0, false, false, CommandSource::MANUAL).code == ResultCode::OUT_OF_RANGE);
    CHECK(rig.hand.setSpeed(1, 60.0f, 0, 0, true, false, CommandSource::MANUAL).code == ResultCode::INVALID_ARGUMENT);

    // Control arbitration: only the active mode's source may move the hand.
    CHECK(rig.hand.setMode(OperatingMode::CAMERA, CommandSource::MANUAL, 100).ok());
    CHECK(rig.hand.setPosition(1, 100.0f, CommandSource::MANUAL, 110).code == ResultCode::WRONG_MODE);
    const float camera_targets[5] = {160.0f, 160.0f, 160.0f, 160.0f, 160.0f};
    CHECK(rig.hand.setPositions(camera_targets, CommandSource::CAMERA, 120).ok());
    CHECK(rig.hand.setPositions(camera_targets, CommandSource::MANUAL, 130).code == ResultCode::WRONG_MODE);
    // Camera source cannot switch modes or clear e-stop.
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::CAMERA, 140).code == ResultCode::SOURCE_NOT_ALLOWED);

    // Gesture playback is only allowed in GESTURE mode.
    CHECK(rig.hand.playGesture("closed_fist", CommandSource::MANUAL, 150).code == ResultCode::WRONG_MODE);
    CHECK(rig.hand.setMode(OperatingMode::GESTURE, CommandSource::MANUAL, 160).ok());
    CHECK(rig.hand.setPosition(1, 100.0f, CommandSource::MANUAL, 170).code == ResultCode::WRONG_MODE);
    CHECK(rig.hand.playGesture("closed_fist", CommandSource::MANUAL, 180).ok());
    // E-stop has highest priority from every source and enters SAFE mode.
    CHECK(rig.hand.emergencyStop(CommandSource::CAMERA, "test estop", 190).ok());
    CHECK(rig.hand.emergencyStopLatched());
    CHECK(rig.hand.mode() == OperatingMode::SAFE);
    for (int i = 0; i < 5; ++i) CHECK(!rig.hand.finger(i).isEnabled());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 200).code == ResultCode::FAULT_ACTIVE);
    CHECK(rig.hand.setPosition(1, 100.0f, CommandSource::MANUAL, 210).code == ResultCode::FAULT_ACTIVE);
    CHECK(rig.hand.clearEmergencyStop(CommandSource::CAMERA, 220).code == ResultCode::SOURCE_NOT_ALLOWED);
    CHECK(rig.hand.clearEmergencyStop(CommandSource::MANUAL, 230).ok());
    CHECK(!rig.hand.emergencyStopLatched());
    CHECK(rig.hand.mode() == OperatingMode::SAFE);
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 240).ok());
    CHECK(!rig.hand.enableAll(CommandSource::CAMERA).ok());
}

void test_camera_link_loss_and_recovery() {
    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::CAMERA, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableAll(CommandSource::MANUAL).ok());
    // HOLD (default) behavior: last target stays, link timeout is reported.
    CHECK(rig.hand.cameraLossBehavior() == CameraLossBehavior::HOLD_LAST_POSITION);
    const float targets[5] = {160.0f, 160.0f, 160.0f, 160.0f, 160.0f};
    CHECK(rig.hand.setPositions(targets, CommandSource::CAMERA, 100).ok());
    CHECK(!rig.hand.cameraLinkLost());
    const uint16_t raw[5] = {kIdleRaw[0], kIdleRaw[1], kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
    rig.now_ms = 100;
    rig.update_n(5, raw);  // to ~150 ms, before the 750 ms timeout
    CHECK(!rig.hand.cameraLinkLost());
    CHECK(rig.hand.finger(0).getTarget() == 160.0f);
    rig.now_ms = 100 + hw::kCameraCommandTimeoutMs + 1;
    rig.hand.update(0.01f, raw, rig.now_ms);
    CHECK(rig.hand.cameraLinkLost());
    // HOLD behavior did not stop or zero the fingers; last target is preserved.
    for (int i = 0; i < 5; ++i) CHECK_NEAR(rig.hand.finger(i).getTarget(), 160.0f, 1e-4);
    HandEvent ev;
    bool lost_event = false;
    while (rig.hand.popEvent(ev)) {
        if (ev.type == HandEventType::CAMERA_LINK_LOST) lost_event = true;
    }
    CHECK(lost_event);
    // A new camera command restores the link.
    CHECK(rig.hand.setPosition(1, 165.0f, CommandSource::CAMERA, rig.now_ms + 10).ok());
    CHECK(!rig.hand.cameraLinkLost());

    // STOP behavior: on timeout all fingers stop where they are.
    CHECK(rig.hand.setCameraLossBehavior(CameraLossBehavior::STOP_MOTION, CommandSource::MANUAL).ok());
    rig.now_ms += 20;
    CHECK(rig.hand.setPositions(targets, CommandSource::CAMERA, rig.now_ms).ok());
    rig.update_n(3, raw);
    const uint32_t last_cmd = rig.now_ms;
    rig.now_ms = last_cmd + hw::kCameraCommandTimeoutMs + 1;
    rig.hand.update(0.01f, raw, rig.now_ms);
    CHECK(rig.hand.cameraLinkLost());
    for (int i = 0; i < 5; ++i) {
        CHECK_NEAR(rig.hand.finger(i).getTarget(), rig.hand.finger(i).getPosition(), 1e-3);
    }
    // Confirm still running after a loss: no spontaneous motion resumes.
    for (int i = 0; i < 3; ++i) {
        for (int f = 0; f < 5; ++f) CHECK(!rig.hand.finger(f).isMoving());
    }
}

void test_gesture_recording_and_playback() {
    Rig rig;
    CHECK(rig.begin_default());
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    CHECK(rig.hand.enableAll(CommandSource::MANUAL).ok());
    const GestureLibrary& lib = rig.hand.gestures();
    CHECK(lib.count() >= 6);
    for (const char* name : {"open_hand", "closed_fist", "pointing", "peace", "thumbs_up", "pinch"}) {
        CHECK(lib.find(name) != nullptr);
    }
    // Move to a custom pose and record it.
    const float pose[5] = {150.0f, 160.0f, 165.0f, 155.0f, 150.0f};
    CHECK(rig.hand.setPositions(pose, CommandSource::MANUAL, 10).ok());
    CHECK(rig.settle());
    CHECK(rig.hand.savePose("custom_pose", CommandSource::MANUAL).ok());
    CHECK(rig.hand.savePose("open_hand", CommandSource::MANUAL).code == ResultCode::INVALID_ARGUMENT);
    CHECK(rig.hand.savePose("bad name!", CommandSource::MANUAL).code == ResultCode::INVALID_ARGUMENT);
    // Return to open, then replay the saved pose in GESTURE mode.
    CHECK(rig.hand.openAll(CommandSource::MANUAL, 50000).ok());
    CHECK(rig.settle());
    CHECK(rig.hand.setMode(OperatingMode::GESTURE, CommandSource::MANUAL, 60000).ok());
    CHECK(rig.hand.playGesture("custom_pose", CommandSource::MANUAL, 60100).ok());
    CHECK(rig.hand.gesturePlaying());
    CHECK(std::strcmp(rig.hand.activeGestureName(), "custom_pose") == 0);
    for (int i = 0; i < 5; ++i) {
        CHECK_NEAR(rig.hand.finger(i).getTarget(), pose[i], 0.5f);
    }
    const uint16_t raw[5] = {kIdleRaw[0], kIdleRaw[1], kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
    rig.now_ms = 60100 + 800;
    rig.hand.update(0.01f, raw, rig.now_ms);
    CHECK(!rig.hand.gesturePlaying());
    HandEvent ev;
    bool finished_event = false;
    bool started_event = false;
    while (rig.hand.popEvent(ev)) {
        if (ev.type == HandEventType::GESTURE_FINISHED) finished_event = true;
        if (ev.type == HandEventType::GESTURE_STARTED) started_event = true;
    }
    CHECK(finished_event);
    CHECK(started_event);
    // A built-in multi-finger gesture maps fractions to calibrated pose.
    CHECK(rig.hand.playGesture("peace", CommandSource::MANUAL, 70000).ok());
    const float open_frac_thumb = calibration::fractionToAngle(*rig.hand.config(0), 1.0f);
    const float open_frac_index = calibration::fractionToAngle(*rig.hand.config(1), 0.0f);
    CHECK_NEAR(rig.hand.finger(0).getTarget(), open_frac_thumb, 1e-3);  // thumb folded
    CHECK_NEAR(rig.hand.finger(1).getTarget(), open_frac_index, 1e-3);  // index extended
    // Saved poses can be overwritten and deleted; built-ins cannot.
    CHECK(rig.hand.deletePose("peace", CommandSource::MANUAL).code == ResultCode::INVALID_ARGUMENT);
    CHECK(rig.hand.deletePose("custom_pose", CommandSource::MANUAL).ok());
    CHECK(lib.find("custom_pose") == nullptr);
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 79000).ok());
    CHECK(rig.hand.loadPose("does_not_exist", CommandSource::MANUAL, 80000).code == ResultCode::NOT_FOUND);
}

void test_modular_finger_removal() {
    MockPwmOutput pwm[5];
    HandController hand;
    IPwmOutput* outs[5] = {&pwm[0], &pwm[1], nullptr, &pwm[3], &pwm[4]};
    CHECK(!hand.begin(outs, finger_config::kConfigs));  // not all five present
    CHECK(hand.availableCount() == 4);
    CHECK(hand.fingerAvailable(0) && hand.fingerAvailable(1) && hand.fingerAvailable(3) && hand.fingerAvailable(4));
    CHECK(!hand.fingerAvailable(2));
    CHECK(hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 0).ok());
    const OpResult enabled = hand.enableAll(CommandSource::MANUAL);
    CHECK(enabled.ok());
    CHECK_NEAR(enabled.value, 4.0f, 1e-6);
    const float targets[5] = {150.0f, 150.0f, 900.0f, 150.0f, 150.0f};
    // Unavailable finger 3 is skipped even if its slot holds a bad value;
    // present fingers still move.
    const OpResult r = hand.setPositions(targets, CommandSource::MANUAL, 10);
    CHECK(r.ok());
    CHECK(!hand.setPosition(3, 150.0f, CommandSource::MANUAL, 20).ok());
    CHECK(hand.setPosition(3, 150.0f, CommandSource::MANUAL, 20).code == ResultCode::NOT_READY);
    CHECK(!hand.jog(3, 1.0f, CommandSource::MANUAL, 30).ok());
    const uint16_t raw[5] = {kIdleRaw[0], kIdleRaw[1], kIdleRaw[2], kIdleRaw[3], kIdleRaw[4]};
    for (int i = 0; i < 4000; ++i) {
        bool moving = false;
        for (uint8_t f = 0; f < 5; ++f) {
            if (hand.fingerAvailable(f) && hand.finger(f).isMoving()) moving = true;
        }
        if (!moving) break;
        hand.update(0.01f, raw, 100 + i * 10);
    }
    CHECK_NEAR(hand.finger(0).getPosition(), 150.0f, 1e-2);
    CHECK_NEAR(hand.finger(1).getPosition(), 150.0f, 1e-2);
    CHECK_NEAR(hand.finger(3).getPosition(), 150.0f, 1e-2);
    CHECK_NEAR(hand.finger(4).getPosition(), 150.0f, 1e-2);
    CHECK(pwm[2].attach_calls == 0);

    // Also verify individual finger config edits are isolated.
    FingerConfig custom[5];
    for (int i = 0; i < 5; ++i) custom[i] = finger_config::kConfigs[i];
    custom[1].max_current_a = 0.55f;
    custom[1].max_speed_deg_s = 90.0f;
    MockPwmOutput pwm2[5];
    HandController hand2;
    IPwmOutput* outs2[5] = {&pwm2[0], &pwm2[1], &pwm2[2], &pwm2[3], &pwm2[4]};
    CHECK(hand2.begin(outs2, custom));
    CHECK_NEAR(hand2.config(1)->max_current_a, 0.55f, 1e-6);
    CHECK_NEAR(hand2.config(0)->max_current_a, finger_config::kConfigs[0].max_current_a, 1e-6);
}

void test_communication_protocol() {
    Rig rig;
    CHECK(rig.begin_default());
    MockTransport tx;
    Communication comm(rig.hand, tx);
    comm.begin(0);

    comm.processLine("{\"command\":\"PING\",\"id\":7}", 10);
    {
        JsonDocument doc;
        CHECK(parseLast(tx, doc));
        CHECK(std::strcmp(doc["type"] | "", "pong") == 0);
        CHECK(doc["id"].as<int>() == 7);
        CHECK(std::strcmp(doc["firmware"] | "", "1.0.0") == 0);
    }
    comm.processLine("{\"command\":\"HELLO\"}", 20);
    {
        JsonDocument doc;
        CHECK(parseLast(tx, doc));
        CHECK(std::strcmp(doc["command"] | "", "HELLO") == 0);
        CHECK(std::strcmp(doc["board"] | "", "PCB Cupid Glyph C6 (GD002)") == 0);
        CHECK(std::strcmp(doc["mcu"] | "", "Espressif ESP32-C6 (ESP32-C6-MINI-1-N4)") == 0);
        CHECK(doc["fingers"].as<int>() == 5);
        CHECK(doc["simulated"].as<bool>() == false);
    }
    // Invalid input is rejected with structured errors and never changes state.
    comm.processLine("{not json", 30);
    CHECK(std::strcmp(responseCode(tx), "INVALID_JSON") == 0);
    comm.processLine("[1,2,3]", 31);
    CHECK(std::strcmp(responseCode(tx), "INVALID_JSON") == 0);
    comm.processLine("{\"id\":9}", 32);
    CHECK(std::strcmp(responseCode(tx), "INVALID_COMMAND") == 0);
    comm.processLine("{\"command\":\"NOPE\"}", 33);
    CHECK(std::strcmp(responseCode(tx), "UNKNOWN_COMMAND") == 0);
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":1}", 34);
    CHECK(std::strcmp(responseCode(tx), "INVALID_ARGUMENT") == 0);
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":1,\"position\":\"45\"}", 35);
    CHECK(std::strcmp(responseCode(tx), "INVALID_ARGUMENT") == 0);
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":1,\"position\":45}", 36);
    CHECK(std::strcmp(responseCode(tx), "WRONG_MODE") == 0);  // boot SAFE mode
    comm.processLine("{\"command\":\"SET_MODE\",\"mode\":\"MANUAL\",\"source\":\"camera\"}", 37);
    CHECK(std::strcmp(responseCode(tx), "SOURCE_NOT_ALLOWED") == 0);
    comm.processLine("{\"command\":\"SET_MODE\",\"mode\":\"MANUAL\",\"source\":\"bogus\"}", 38);
    CHECK(std::strcmp(responseCode(tx), "INVALID_ARGUMENT") == 0);
    comm.processLine("{\"command\":\"SET_MODE\",\"mode\":\"MANUAL\"}", 39);
    CHECK(rig.hand.mode() == OperatingMode::MANUAL);
    comm.processLine("{\"command\":\"ENABLE\",\"finger\":1}", 40);
    {
        JsonDocument doc;
        CHECK(parseLast(tx, doc));
        CHECK(doc["ok"].as<bool>() == true);
    }
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":1,\"position\":160}", 50);
    CHECK(rig.hand.finger(0).getTarget() == 160.0f);
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":1,\"position\":999}", 60);
    CHECK(std::strcmp(responseCode(tx), "OUT_OF_RANGE") == 0);
    CHECK(rig.hand.finger(0).getTarget() == 160.0f);  // rejected command did not bypass limits
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":99,\"position\":90}", 61);
    CHECK(std::strcmp(responseCode(tx), "UNKNOWN_FINGER") == 0);
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":2,\"position\":160}", 62);
    CHECK(std::strcmp(responseCode(tx), "DISABLED") == 0);
    comm.processLine("{\"command\":\"JOG\",\"finger\":1,\"delta\":999}", 63);
    CHECK(std::strcmp(responseCode(tx), "OUT_OF_RANGE") == 0);
    comm.processLine("{\"command\":\"SET_POSITIONS\",\"positions\":[1,2,3]}", 64);
    CHECK(std::strcmp(responseCode(tx), "INVALID_ARGUMENT") == 0);
    comm.processLine("{\"command\":\"SET_POSITIONS\",\"positions\":[100,100,100,100,100],\"source\":\"camera\"}", 65);
    CHECK(std::strcmp(responseCode(tx), "WRONG_MODE") == 0);
    // Source spoofing: camera cannot issue manual commands, manual is rejected in CAMERA.
    comm.processLine("{\"command\":\"SET_MODE\",\"mode\":\"CAMERA\",\"source\":\"camera\"}", 66);
    CHECK(std::strcmp(responseCode(tx), "SOURCE_NOT_ALLOWED") == 0);
    comm.processLine("{\"command\":\"SET_MODE\",\"mode\":\"CAMERA\"}", 67);
    comm.processLine("{\"command\":\"SET_POSITIONS\",\"positions\":[160,160,160,160,160],\"source\":\"camera\"}", 68);
    {
        JsonDocument doc;
        CHECK(parseLast(tx, doc));
        CHECK(doc["ok"].as<bool>() == true);
    }
    comm.processLine("{\"command\":\"SET_POSITION\",\"finger\":1,\"position\":80,\"source\":\"manual\"}", 69);
    CHECK(std::strcmp(responseCode(tx), "WRONG_MODE") == 0);

    // GET_STATUS emits ack + telemetry with open-loop labelling and per-finger channels.
    comm.processLine("{\"command\":\"GET_STATUS\",\"id\":11}", 100);
    {
        JsonDocument doc;
        CHECK(parseLast(tx, doc));
        CHECK(std::strcmp(doc["type"] | "", "telemetry") == 0);
        CHECK(doc["protocol"].as<int>() == 1);
        CHECK(doc["simulated"].as<bool>() == false);
        CHECK(doc["position_feedback_available"].as<bool>() == false);
        CHECK(std::strcmp(doc["position_feedback_source"] | "", "none") == 0);
        CHECK(doc["fingers"].size() == 5);
        CHECK(doc["configured_fingers"].as<int>() == 5);
        int idx = 0;
        for (JsonObjectConst f : doc["fingers"].as<JsonArrayConst>()) {
            CHECK(f["id"].as<int>() == idx + 1);
            CHECK(f["available"].as<bool>() == true);
            CHECK(std::strcmp(f["position_feedback"] | "", "open_loop_trajectory") == 0);
            CHECK(f["servo_gpio"].as<int>() == hw::kServoGpio[idx]);
            CHECK(f["current_gpio"].as<int>() == hw::kCurrentSenseGpio[idx]);
            CHECK(f["input_gpio"].as<int>() == hw::kInputGpio[idx]);
            CHECK(f["estimated_force_n"].isNull());
            CHECK(f["shunt_voltage"].as<float>() >= 0.0f);
            ++idx;
        }
    }
    // GET_CONFIG exposes ADC / wiring / attenuation.
    comm.processLine("{\"command\":\"GET_CONFIG\"}", 110);
    {
        JsonDocument doc;
        CHECK(parseLast(tx, doc));
        CHECK(std::strcmp(doc["type"] | "", "config") == 0);
        CHECK(doc["adc"]["resolution_bits"].as<int>() == 12);
        CHECK_NEAR(doc["adc"]["full_scale_volts"].as<float>(), 1.9f, 1e-6);
        CHECK(doc["wiring"]["led_gpio"].as<int>() == 23);
        CHECK(doc["wiring"]["i2c_available"].as<bool>() == false);
        CHECK_NEAR(doc["wiring"]["shunt_bank_ohms"].as<float>(), hw::kShuntBankOhms, 1e-6);
    }
    // E-stop via protocol emits an event from tick() and latches SAFE.
    comm.processLine("{\"command\":\"EMERGENCY_STOP\",\"reason\":\"unit test\",\"source\":\"camera\"}", 120);
    CHECK(rig.hand.emergencyStopLatched());
    comm.tick(130);  // drains event + emits telemetry at 100 ms period
    CHECK(anyLineHas(tx, "event", "estop"));
    CHECK(tx.sent.size() > 0);
    // Oversized frame rejected by framing check.
    tx.sent.clear();
    tx.inbound.emplace_back(800, 'x');
    comm.tick(140);
    CHECK(std::strcmp(responseCode(tx), "FRAME_TOO_LONG") == 0);
    // Empty queue produces no unexpected errors.
    tx.sent.clear();
    comm.tick(150);
    CHECK(tx.sent.empty());
}

void test_limit_switches_and_finger_selection() {
    Rig rig;
    CHECK(rig.begin_default());
    MockTransport tx;
    Communication comm(rig.hand, tx);
    comm.begin(0);

    // Simulate active-LOW switches attached only on I1 (index 0) and I3 (index 2).
    rig.hand.setAuxInput(0, true, 0);
    rig.hand.setAuxInput(2, true, 0);
    CHECK(rig.hand.rescanFingers(CommandSource::SYSTEM, 0).ok());
    CHECK(rig.hand.fingerSelectMode() == FingerSelectMode::AUTO);
    CHECK(rig.hand.configuredCount() == 5);
    CHECK(rig.hand.availableCount() == 2);
    CHECK(rig.hand.fingerAvailable(0) && !rig.hand.fingerAvailable(1) && rig.hand.fingerAvailable(2));

    // Detached finger 2 reports NOT_READY on control and non-fault "detached" in telemetry.
    CHECK(rig.hand.enableFinger(2, CommandSource::MANUAL).code == ResultCode::NOT_READY);
    comm.processLine("{\"id\":10,\"command\":\"GET_STATUS\"}", 10);
    {
        JsonDocument doc;
        CHECK(parseLast(tx, doc));
        CHECK(std::strcmp(doc["finger_select_mode"] | "", "auto") == 0);
        CHECK(doc["attached_fingers"].as<int>() == 2);
        CHECK(doc["configured_fingers"].as<int>() == 5);
        JsonObjectConst f2 = doc["fingers"][1];
        CHECK(f2["available"].as<bool>() == false);
        CHECK(f2["configured"].as<bool>() == true);
        CHECK(f2["fault"].as<bool>() == false);
        CHECK(std::strcmp(f2["fault_code"] | "", "NONE") == 0);
        CHECK(std::strcmp(f2["calibration_status"] | "", "detached") == 0);
    }

    // Finger 1 rests on its home switch (LOW) at scan time, so it can move off home without stalling.
    CHECK(rig.hand.setMode(OperatingMode::MANUAL, CommandSource::MANUAL, 20).ok());
    CHECK(rig.hand.enableFinger(1, CommandSource::MANUAL).ok());
    CHECK(rig.hand.setPosition(1, 150.0f, CommandSource::MANUAL, 30).ok());
    rig.update_n(15, kIdleRaw, 0.01f);
    CHECK(rig.hand.finger(0).getPosition() > 1.0f);

    // Clear home switch (HIGH), continue increasing toward 179, then trip active-LOW limit switch.
    rig.hand.setAuxInput(0, false, 200);
    CHECK(!rig.hand.limitTriggered(0));
    CHECK(rig.hand.setPosition(1, 179.0f, CommandSource::MANUAL, 210).ok());
    rig.update_n(5, kIdleRaw, 0.01f);
    rig.hand.setAuxInput(0, true, 260);
    CHECK(rig.hand.limitTriggered(0));
    CHECK(rig.hand.limitHitDirection(0) == 1);
    CHECK(!rig.hand.finger(0).isMoving());
    // Advancing further in +direction is blocked; reversing off switch is permitted.
    CHECK(rig.hand.setPosition(1, 179.5f, CommandSource::MANUAL, 270).code == ResultCode::LIMIT_VIOLATION);
    CHECK(rig.hand.setPosition(1, 150.0f, CommandSource::MANUAL, 275).ok());
    rig.hand.setAuxInput(0, false, 300);
    CHECK(!rig.hand.limitTriggered(0));

    // Hot-plugging switch I2 (HIGH -> LOW) in AUTO mode attaches finger 2.
    rig.hand.setAuxInput(1, true, 320);
    CHECK(rig.hand.fingerAvailable(1));
    CHECK(rig.hand.availableCount() == 3);

    // Manual finger selection via protocol; camera source is rejected.
    comm.processLine("{\"id\":11,\"command\":\"SET_FINGER_SELECTION\",\"fingers\":[false,true,false,false,true],\"source\":\"camera\"}", 330);
    CHECK(std::strcmp(responseCode(tx), "SOURCE_NOT_ALLOWED") == 0);
    comm.processLine("{\"id\":12,\"command\":\"SET_FINGER_SELECTION\",\"fingers\":[false,true,false,false,true]}", 340);
    CHECK(rig.hand.fingerSelectMode() == FingerSelectMode::MANUAL);
    CHECK(rig.hand.availableCount() == 2);
    CHECK(!rig.hand.fingerAvailable(0) && rig.hand.fingerAvailable(1) && rig.hand.fingerAvailable(4));

    comm.processLine("{\"id\":13,\"command\":\"SET_FINGER_MODE\",\"mode\":\"auto\"}", 350);
    CHECK(rig.hand.fingerSelectMode() == FingerSelectMode::AUTO);
    CHECK(rig.hand.availableCount() == 3);
}

}  // namespace

int run_firmware_tests_impl() {
    test_hardware_config_and_finger_instances();
    test_boot_safe_state();
    test_individual_finger_movement();
    test_five_finger_simultaneous();
    test_jog_controls();
    test_servo_calibration_and_pwm();
    test_current_conversion_and_filtering();
    test_contact_detection();
    test_overcurrent_protection_and_isolation();
    test_motion_profiles_and_control_priority();
    test_camera_link_loss_and_recovery();
    test_gesture_recording_and_playback();
    test_modular_finger_removal();
    test_communication_protocol();
    test_limit_switches_and_finger_selection();

    std::cout << "Firmware tests: " << (g_checks - g_failures) << "/" << g_checks << " checks passed" << std::endl;
    if (g_failures > 0) {
        std::cerr << g_failures << " check(s) FAILED" << std::endl;
        return 1;
    }
    return 0;
}

#if defined(_WIN32)
// Windows Application Control on some machines blocks newly built EXEs. The
// shared-library entry point lets a Python process load and run the same tests.
extern "C" __declspec(dllexport) int run_firmware_tests(void) { return run_firmware_tests_impl(); }
#endif

#ifndef FIRMWARE_TEST_DLL
int main() { return run_firmware_tests_impl(); }
#endif
