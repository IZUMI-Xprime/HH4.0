#include "ServoManager.h"

#include <cmath>

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

ServoManager::ServoManager() {
    for (uint8_t i = 0; i < kMaxOutputs; ++i) {
        configs_[i] = nullptr;
        outputs_[i] = nullptr;
        attached_[i] = false;
    }
}

void ServoManager::configure(uint8_t index, const FingerConfig* config, IPwmOutput* output) {
    if (index >= kMaxOutputs) return;
    configs_[index] = config;
    outputs_[index] = output;
    attached_[index] = false;
}

bool ServoManager::isValid(uint8_t index) const {
    return index < kMaxOutputs && configs_[index] != nullptr && outputs_[index] != nullptr;
}

bool ServoManager::writeAngle(uint8_t index, float angle_deg) {
    if (!isValid(index)) return false;
    if (!std::isfinite(angle_deg)) return false;

    const FingerConfig& cfg = *configs_[index];
    IPwmOutput* out = outputs_[index];

    if (!attached_[index]) {
        if (!out->attach(cfg.servo_gpio, cfg.pwm_frequency_hz, cfg.pwm_resolution_bits)) {
            return false;
        }
        attached_[index] = true;
    }
    return out->writePulseUs(angleToPulseUs(cfg, angle_deg));
}

void ServoManager::detach(uint8_t index) {
    if (!isValid(index)) return;
    if (attached_[index]) {
        outputs_[index]->detach();
        attached_[index] = false;
    }
}

uint32_t ServoManager::angleToPulseUs(const FingerConfig& config, float angle_deg) {
    const float span = config.pwm_angle_max_deg - config.pwm_angle_min_deg;
    if (span <= 0.0f) return config.pwm_pulse_min_us;

    float t = (angle_deg - config.pwm_angle_min_deg) / span;
    t = clampf(t, 0.0f, 1.0f);
    if (config.servo_inverted) t = 1.0f - t;

    const float pulse = static_cast<float>(config.pwm_pulse_min_us) +
                        t * static_cast<float>(config.pwm_pulse_max_us - config.pwm_pulse_min_us);
    return static_cast<uint32_t>(std::lround(pulse));
}

uint32_t ServoManager::pulseToDuty(uint32_t pulse_us, uint32_t frequency_hz, uint8_t resolution_bits) {
    if (frequency_hz == 0 || resolution_bits == 0 || resolution_bits > 20) return 0;
    const uint64_t period_us = 1000000ULL / frequency_hz;
    if (period_us == 0) return 0;
    const uint64_t max_duty = (1ULL << resolution_bits) - 1ULL;
    if (pulse_us >= period_us) return static_cast<uint32_t>(max_duty);
    const uint64_t duty = (static_cast<uint64_t>(pulse_us) * (1ULL << resolution_bits) + period_us / 2ULL) / period_us;
    return static_cast<uint32_t>(duty > max_duty ? max_duty : duty);
}
