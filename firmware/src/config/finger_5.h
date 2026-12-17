// Finger 5 (Little) configuration. Edit this file only for the little finger.
#pragma once

#include "finger_types.h"
#include "hardware_config.h"

// PLACEHOLDER MECHANICAL VALUES: verify on the assembled finger.
constexpr FingerConfig kFinger5Config = {
    5, "Little",
    hw::kServoGpio[4], hw::kCurrentSenseGpio[4], hw::kInputGpio[4],

    hw::kDefaultPwmFrequencyHz, hw::kDefaultPwmResolutionBits,
    500, 2500, 0.0f, 180.0f, false,

    0.0f, 180.0f,       // safe travel (full 0-180 servo range)
    150.0f, 35.0f,      // open / closed [TODO calibrate]

    120.0f, 380.0f, 1900.0f,
    70.0f, 220.0f, 1000.0f,
    MotionProfile::TRAPEZOID,

    hw::kShuntBankOhms, 1.0f, 0.0f,
    0.050f,
    0.35f, 3, 4,

    0.030f, 0.35f, 60,
    0.40f, 0.60f, 120,

    false, 0.0f, 0.0f,
};
