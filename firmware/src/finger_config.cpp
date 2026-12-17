#include "finger_config.h"

#include <cmath>

#include "config/finger_1.h"
#include "config/finger_2.h"
#include "config/finger_3.h"
#include "config/finger_4.h"
#include "config/finger_5.h"

namespace finger_config {

const FingerConfig kConfigs[kCount] = {
    kFinger1Config, kFinger2Config, kFinger3Config, kFinger4Config, kFinger5Config,
};

namespace {
bool finitePositive(float v) { return std::isfinite(v) && v > 0.0f; }
bool finiteNonNegative(float v) { return std::isfinite(v) && v >= 0.0f; }
}  // namespace

bool validate(const FingerConfig& c) {
    if (c.id < 1 || c.id > kCount) return false;
    if (c.name == nullptr) return false;

    // PWM / pulse mapping
    if (c.pwm_frequency_hz < 40 || c.pwm_frequency_hz > 400) return false;
    if (c.pwm_resolution_bits < 8 || c.pwm_resolution_bits > 14) return false;
    if (c.pwm_pulse_min_us < 100 || c.pwm_pulse_max_us > 2500) return false;
    if (c.pwm_pulse_min_us >= c.pwm_pulse_max_us) return false;
    if (!std::isfinite(c.pwm_angle_min_deg) || !std::isfinite(c.pwm_angle_max_deg)) return false;
    if (c.pwm_angle_min_deg >= c.pwm_angle_max_deg) return false;

    // Safe command domain. Open and closed must lie inside the safe limits.
    const float lo = c.min_angle_deg;
    const float hi = c.max_angle_deg;
    if (!std::isfinite(lo) || !std::isfinite(hi) || lo >= hi) return false;
    if (c.pwm_angle_min_deg <= lo && c.pwm_angle_max_deg >= hi) {
        // Normal case: safe travel is inside the PWM mapping range.
    } else if (!(lo >= c.pwm_angle_min_deg && hi <= c.pwm_angle_max_deg)) {
        return false;
    }
    if (!(c.open_angle_deg >= lo && c.open_angle_deg <= hi)) return false;
    if (!(c.closed_angle_deg >= lo && c.closed_angle_deg <= hi)) return false;
    if (std::fabs(c.open_angle_deg - c.closed_angle_deg) < 1.0f) return false;

    // Motion
    if (!finitePositive(c.max_speed_deg_s) || !finitePositive(c.max_accel_deg_s2) ||
        !finitePositive(c.max_jerk_deg_s3)) {
        return false;
    }
    if (!finitePositive(c.default_speed_deg_s) || c.default_speed_deg_s > c.max_speed_deg_s) return false;
    if (!finitePositive(c.default_accel_deg_s2) || c.default_accel_deg_s2 > c.max_accel_deg_s2) return false;
    if (!finitePositive(c.default_jerk_deg_s3) || c.default_jerk_deg_s3 > c.max_jerk_deg_s3) return false;

    // Current channel
    if (!finitePositive(c.shunt_ohms) || !finitePositive(c.voltage_gain)) return false;
    if (!std::isfinite(c.voltage_offset_v)) return false;
    if (!finiteNonNegative(c.idle_baseline_current_a)) return false;
    if (!(c.filter_alpha > 0.0f && c.filter_alpha <= 1.0f)) return false;
    if (!(c.median_window == 1 || c.median_window == 3 || c.median_window == 5 || c.median_window == 7)) return false;
    if (c.moving_average_window < 1 || c.moving_average_window > 16) return false;

    if (!finitePositive(c.contact_delta_a) || c.contact_delta_a > c.warn_current_a) return false;
    if (!(c.contact_hysteresis >= 0.0f && c.contact_hysteresis < 1.0f)) return false;
    if (c.contact_hold_ms == 0 || c.contact_hold_ms > 5000) return false;

    if (!finitePositive(c.warn_current_a) || !finitePositive(c.max_current_a)) return false;
    if (c.warn_current_a >= c.max_current_a) return false;
    if (c.overload_duration_ms == 0 || c.overload_duration_ms > 5000) return false;

    if (c.has_force_calibration) {
        if (!std::isfinite(c.force_n_per_a) || !std::isfinite(c.force_offset_n)) return false;
        if (!finitePositive(c.force_n_per_a)) return false;
    }
    return true;
}

bool validateAll(uint8_t* outIndex) {
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!validate(kConfigs[i])) {
            if (outIndex != nullptr) *outIndex = i;
            return false;
        }
        if (kConfigs[i].id != static_cast<uint8_t>(i + 1)) {
            if (outIndex != nullptr) *outIndex = i;
            return false;
        }
    }
    return true;
}

}  // namespace finger_config
