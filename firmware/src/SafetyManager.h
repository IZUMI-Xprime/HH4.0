// Global emergency-stop latch and camera-link watchdog.
#pragma once

#include <stdint.h>

enum class CameraLossBehavior : uint8_t {
    HOLD_LAST_POSITION = 0,  // finish the current trajectory and hold
    STOP_MOTION = 1,         // freeze every finger at its current reference
};

class SafetyManager {
  public:
    void begin(uint32_t now_ms, uint32_t camera_timeout_ms);

    // Emergency stop is latched. It has priority over every other command.
    void latchEmergencyStop(const char* reason, uint32_t now_ms);
    void clearEmergencyStop();
    bool emergencyStopLatched() const { return estop_; }
    const char* emergencyStopReason() const { return estop_reason_; }
    uint32_t emergencyStopTimeMs() const { return estop_time_ms_; }

    // Camera watchdog
    void noteCameraCommand(uint32_t now_ms);
    void resetCameraWatchdog(uint32_t now_ms);
    bool cameraTimedOut(uint32_t now_ms) const;

    void setCameraLossBehavior(CameraLossBehavior behavior) { loss_behavior_ = behavior; }
    CameraLossBehavior cameraLossBehavior() const { return loss_behavior_; }

  private:
    bool estop_;
    char estop_reason_[48];
    uint32_t estop_time_ms_;
    uint32_t last_camera_command_ms_;
    uint32_t camera_timeout_ms_;
    CameraLossBehavior loss_behavior_;
};
