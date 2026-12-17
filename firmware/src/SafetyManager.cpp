#include "SafetyManager.h"

#include <cstring>

#include "hardware_config.h"

void SafetyManager::begin(uint32_t now_ms, uint32_t camera_timeout_ms) {
    estop_ = false;
    estop_reason_[0] = '\0';
    estop_time_ms_ = 0;
    last_camera_command_ms_ = now_ms;
    camera_timeout_ms_ = camera_timeout_ms;
    loss_behavior_ = CameraLossBehavior::HOLD_LAST_POSITION;
}

void SafetyManager::latchEmergencyStop(const char* reason, uint32_t now_ms) {
    estop_ = true;
    estop_time_ms_ = now_ms;
    if (reason == nullptr || reason[0] == '\0') {
        std::strncpy(estop_reason_, "emergency stop", sizeof(estop_reason_) - 1);
    } else {
        std::strncpy(estop_reason_, reason, sizeof(estop_reason_) - 1);
    }
    estop_reason_[sizeof(estop_reason_) - 1] = '\0';
}

void SafetyManager::clearEmergencyStop() {
    estop_ = false;
    estop_reason_[0] = '\0';
}

void SafetyManager::noteCameraCommand(uint32_t now_ms) {
    last_camera_command_ms_ = now_ms;
}

void SafetyManager::resetCameraWatchdog(uint32_t now_ms) {
    last_camera_command_ms_ = now_ms;
}

bool SafetyManager::cameraTimedOut(uint32_t now_ms) const {
    if (camera_timeout_ms_ == 0) return false;
    return static_cast<uint32_t>(now_ms - last_camera_command_ms_) > camera_timeout_ms_;
}
