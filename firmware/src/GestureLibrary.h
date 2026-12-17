// Built-in gesture poses plus a fixed-capacity table of user-saved poses.
// A gesture keyframe stores a per-finger fraction: 0 = open, 1 = closed.
// Fractions are resolved through each finger's calibrated open/closed angles,
// so replacing a servo or re-calibrating does not require editing the gestures.
#pragma once

#include <stdint.h>

#include "hardware_config.h"

struct GestureKeyframe {
    float fraction[hw::kFingerCount];
    uint32_t duration_ms;  // time until the next keyframe, or end of playback
};

struct Gesture {
    char name[24];
    GestureKeyframe keyframes[8];
    uint8_t keyframe_count;
    bool builtin;
};

enum class GestureAddResult : uint8_t {
    OK = 0,
    BUILTIN_NAME,
    INVALID_NAME,
    STORAGE_FULL,
};

class GestureLibrary {
  public:
    static constexpr uint8_t kMaxGestures = 14;  // 6 built-ins + 8 custom poses
    static constexpr uint8_t kBuiltinCount = 6;

    GestureLibrary();

    void begin();
    uint8_t count() const { return count_; }
    const Gesture* at(uint8_t index) const;
    const Gesture* find(const char* name) const;

    GestureAddResult addSavedPose(const char* name, const float fractions[hw::kFingerCount]);

    // Only custom poses can be removed; built-in gestures are immutable.
    bool removeSavedPose(const char* name);

    static bool isValidName(const char* name);

  private:
    Gesture gestures_[kMaxGestures];
    uint8_t count_;

    void addBuiltin(const char* name, const float f0, const float f1, const float f2,
                    const float f3, const float f4, uint32_t duration_ms);
    int findIndex(const char* name) const;
};
