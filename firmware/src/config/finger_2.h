// Finger 2 (Index) configuration. Edit this file only for the index finger.
#pragma once

#include "finger_types.h"
#include "hardware_config.h"

// PLACEHOLDER MECHANICAL VALUES: verify on the assembled finger.
constexpr FingerConfig kFinger2Config = {
    2, "Index",
    hw::kServoGpio[1], hw::kCurrentSenseGpio[1], hw::kInputGpio[1],

    hw::kDefaultPwmFrequencyHz, hw::kDefaultPwmResolutionBits,
    500, 2500, 0.0f, 180.0f, false,

    0.0f, 180.0f,       // safe travel (full 0-180 servo range)
    160.0f, 25.0f,      // open / closed [TODO calibrate]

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
