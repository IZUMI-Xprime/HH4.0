// Calibration helpers shared by the finger controller and protocol layer.
#pragma once

#include "finger_types.h"

namespace calibration {

constexpr float kEpsilon = 1.0e-4f;

bool finite(float v);
bool angleInRange(const FingerConfig& cfg, float angle_deg);

// Open/closed positions and both safe limits must stay ordered and inside the
// finger's PWM angle span.
bool validMechanical(const FingerConfig& cfg, float min_deg, float max_deg,
                     float open_deg, float closed_deg);

// 0.0 = calibrated open, 1.0 = calibrated closed. The result may be clamped.
float angleToFraction(const FingerConfig& cfg, float angle_deg);

// Linear interpolation between the calibrated open and closed angles, clamped
// to the finger's safe limits.
float fractionToAngle(const FingerConfig& cfg, float fraction);

}  // namespace calibration
