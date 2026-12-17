// Finger 4 (Ring) configuration. Edit this file only for the ring finger.
#pragma once

#include "finger_types.h"
#include "hardware_config.h"

// PLACEHOLDER MECHANICAL VALUES: verify on the assembled finger.
constexpr FingerConfig kFinger4Config = {
    4, "Ring",
    hw::kServoGpio[3], hw::kCurrentSenseGpio[3], hw::kInputGpio[3],

    hw::kDefaultPwmFrequencyHz, hw::kDefaultPwmResolutionBits,
    500, 2500, 0.0f, 180.0f, false,

    0.0f, 180.0f,       // safe travel (full 0-180 servo range)
    155.0f, 30.0f,      // open / closed [TODO calibrate]

    130.0f, 400.0f, 2000.0f,
    75.0f, 240.0f, 1100.0f,
    MotionProfile::TRAPEZOID,

    hw::kShuntBankOhms, 1.0f, 0.0f,
    0.055f,
    0.35f, 3, 4,

    0.035f, 0.35f, 60,
    0.45f, 0.65f, 120,

    false, 0.0f, 0.0f,
};
