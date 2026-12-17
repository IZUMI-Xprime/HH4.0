#include "Calibration.h"

#include <cmath>

namespace calibration {

bool finite(float v) { return std::isfinite(v); }

bool angleInRange(const FingerConfig& cfg, float angle_deg) {
    return finite(angle_deg) && angle_deg >= cfg.min_angle_deg && angle_deg <= cfg.max_angle_deg;
}

bool validMechanical(const FingerConfig& cfg, float min_deg, float max_deg,
                     float open_deg, float closed_deg) {
    if (!finite(min_deg) || !finite(max_deg) || !finite(open_deg) || !finite(closed_deg)) return false;
    if (min_deg >= max_deg) return false;
    if (open_deg < min_deg || open_deg > max_deg) return false;
    if (closed_deg < min_deg || closed_deg > max_deg) return false;
    if (std::fabs(open_deg - closed_deg) < 1.0f) return false;
    // The safe command range must itself be inside the PWM mapping range.
    if (min_deg < cfg.pwm_angle_min_deg || max_deg > cfg.pwm_angle_max_deg) return false;
    return true;
}

float angleToFraction(const FingerConfig& cfg, float angle_deg) {
    const float span = cfg.closed_angle_deg - cfg.open_angle_deg;
    if (std::fabs(span) < 1.0e-4f) return 0.0f;
    float f = (angle_deg - cfg.open_angle_deg) / span;
    if (f < 0.0f) f = 0.0f;
    if (f > 1.0f) f = 1.0f;
    return f;
}

float fractionToAngle(const FingerConfig& cfg, float fraction) {
    if (fraction < 0.0f) fraction = 0.0f;
    if (fraction > 1.0f) fraction = 1.0f;
    float angle = cfg.open_angle_deg + fraction * (cfg.closed_angle_deg - cfg.open_angle_deg);
    if (angle < cfg.min_angle_deg) angle = cfg.min_angle_deg;
    if (angle > cfg.max_angle_deg) angle = cfg.max_angle_deg;
    return angle;
}

}  // namespace calibration
