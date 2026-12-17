// Finger 1 (Thumb) configuration. Edit this file only for the thumb.
#pragma once

#include "finger_types.h"
#include "hardware_config.h"

// PLACEHOLDER MECHANICAL VALUES: the supplied CAD image has no dimensions or
// joint limits. Confirm every angle below on the assembled finger before use.
constexpr FingerConfig kFinger1Config = {
    1, "Thumb",
    hw::kServoGpio[0], hw::kCurrentSenseGpio[0], hw::kInputGpio[0],

    hw::kDefaultPwmFrequencyHz, hw::kDefaultPwmResolutionBits,
    500, 2500, 0.0f, 180.0f, false,

    0.0f, 180.0f,       // safe travel (full 0-180 servo range)
    150.0f, 35.0f,      // open / closed [TODO calibrate]

    120.0f, 360.0f, 1800.0f,
    70.0f, 220.0f, 1000.0f,
    MotionProfile::TRAPEZOID,

    hw::kShuntBankOhms, 1.0f, 0.0f,
    0.060f,             // initial idle baseline [TODO calibrate]
    0.35f, 3, 4,        // EMA, median window, moving-average window

    0.040f, 0.35f, 60,  // contact delta, hysteresis, hold time
    0.50f, 0.70f, 120,  // warning, maximum, overload duration

    false, 0.0f, 0.0f,
};
