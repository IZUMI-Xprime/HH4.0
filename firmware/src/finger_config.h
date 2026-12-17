// Provides the five independent FingerConfig records and validates them.
#pragma once

#include "finger_types.h"

namespace finger_config {

constexpr uint8_t kCount = 5;
extern const FingerConfig kConfigs[kCount];

// Returns true when every finger configuration is internally valid. On a
// failure, outIndex receives the offending finger index (0..4) when non-null.
bool validateAll(uint8_t* outIndex = nullptr);

// Validates one record: finite values, angle order, pulse width, filtering and
// current thresholds. The hardware pin uniqueness is checked at compile time.
bool validate(const FingerConfig& c);

}  // namespace finger_config
