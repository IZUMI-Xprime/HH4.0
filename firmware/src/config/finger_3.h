// Finger 3 (Middle) configuration. Edit this file only for the middle finger.
#pragma once

#include "finger_types.h"
#include "hardware_config.h"

// PLACEHOLDER MECHANICAL VALUES: verify on the assembled finger.
constexpr FingerConfig kFinger3Config = {
    3, "Middle",
    hw::kServoGpio[2], hw::kCurrentSenseGpio[2], hw::kInputGpio[2],

    hw::kDefaultPwmFrequencyHz, hw::kDefaultPwmResolutionBits,
    500, 2500, 0.0f, 180.0f, false,

    0.0f, 180.0f,       // safe travel (full 0-180 servo range)
    160.0f, 20.0f,      // open / closed [TODO calibrate]

    140.0f, 420.0f, 2200.0f,
    80.0f, 260.0f, 1200.0f,
    MotionProfile::TRAPEZOID,

    hw::kShuntBankOhms, 1.0f, 0.0f,
    0.060f,
    0.35f, 3, 4,

    0.035f, 0.35f, 60,
    0.50f, 0.70f, 120,

    false, 0.0f, 0.0f,
};
