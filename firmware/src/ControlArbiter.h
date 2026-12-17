// Decides which command source may move the hand in the active mode.
//
// Priority (highest first):
//   1. Emergency stop (HandController bypasses the arbiter for ESTOP)
//   2. Hardware fault protection (per-finger latch)
//   3. Manual control
//   4. Camera tracking
//   5. Gesture playback
//
// Only one mode is active. A command is accepted only when its source owns
// motion in that mode, so manual, camera and gesture clients cannot fight.
#pragma once

#include "types.h"

enum class CommandClass : uint8_t {
    MOTION = 0,          // SET_POSITION, SET_POSITIONS, JOG, OPEN, CLOSE, LOAD_POSE
    PLAYBACK_TRIGGER,    // PLAY_GESTURE
    CALIBRATION,         // CALIBRATE actions and force calibration
    ENABLE,              // ENABLE
    MAINTENANCE,         // STOP, DISABLE, RELAX, RESET_FAULT, SET_MODE, SET_SPEED, ...
};

class ControlArbiter {
  public:
    ControlArbiter();

    void begin(OperatingMode mode);
    void setModeRaw(OperatingMode mode) { mode_ = mode; }
    OperatingMode mode() const { return mode_; }

    // Mode changes come only from a human/system interface.
    bool canSwitchMode(CommandSource source) const;

    bool allows(CommandSource source, CommandClass command) const;

  private:
    OperatingMode mode_;
};
