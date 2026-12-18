// Top-level hand orchestration: five FingerControllers, mode arbitration,
// global safety, gestures, camera watchdog and an event queue for logging.
#pragma once

#include <stdint.h>

#include "ControlArbiter.h"
#include "FingerController.h"
#include "GestureLibrary.h"
#include "SafetyManager.h"
#include "finger_config.h"
#include "hal.h"
#include "hardware_config.h"

enum class HandEventType : uint8_t {
    FINGER_FAULT = 0,
    FINGER_WARNING,
    CONTACT_ON,
    CONTACT_OFF,
    CAMERA_LINK_LOST,
    CAMERA_LINK_RESTORED,
    ESTOP,
    ESTOP_CLEARED,
    MODE_CHANGE,
    GESTURE_STARTED,
    GESTURE_FINISHED,
    LIMIT_TRIGGERED,
    LIMIT_CLEARED,
    FINGER_PRESENCE,
};

struct HandEvent {
    HandEventType type;
    uint8_t finger;  // 1..5, or 0 for hand-wide events
    uint32_t timestamp_ms;
    char message[64];
};

class HandController {
  public:
    static constexpr uint8_t kCount = hw::kFingerCount;
    static constexpr uint8_t kEventCapacity = 24;

    HandController();

    // outputs[i] must remain alive for the lifetime of the controller.
    // Returns true only when all five fingers are configured and valid. A
    // single invalid finger is marked unavailable; the others still run.
    bool begin(IPwmOutput* outputs[kCount], const FingerConfig* configs = finger_config::kConfigs);

    // Advance all fingers by dt_s, using raw ADC counts and a millisecond clock.
    void update(float dt_s, const uint16_t raw_adc[kCount], uint32_t now_ms);

    // --- Mode and global safety -------------------------------------------
    OpResult setMode(OperatingMode mode, CommandSource source, uint32_t now_ms);
    OpResult emergencyStop(CommandSource source, const char* reason, uint32_t now_ms);
    OpResult clearEmergencyStop(CommandSource source, uint32_t now_ms);
    OpResult setCameraLossBehavior(CameraLossBehavior behavior, CommandSource source);
    OperatingMode mode() const { return arbiter_.mode(); }
    bool emergencyStopLatched() const { return safety_.emergencyStopLatched(); }
    const char* emergencyStopReason() const { return safety_.emergencyStopReason(); }
    bool cameraLinkLost() const { return camera_link_lost_; }
    CameraLossBehavior cameraLossBehavior() const { return safety_.cameraLossBehavior(); }

    // --- Per-finger motion -------------------------------------------------
    OpResult setPosition(int finger_number, float angle_deg, CommandSource source, uint32_t now_ms);
    OpResult setPositions(const float angles_deg[kCount], CommandSource source, uint32_t now_ms);
    OpResult jog(int finger_number, float delta_deg, CommandSource source, uint32_t now_ms);
    OpResult openFinger(int finger_number, CommandSource source, uint32_t now_ms);
    OpResult closeFinger(int finger_number, CommandSource source, uint32_t now_ms);
    OpResult openAll(CommandSource source, uint32_t now_ms);
    OpResult closeAll(CommandSource source, uint32_t now_ms);

    // --- Per-finger maintenance -------------------------------------------
    OpResult stopFinger(int finger_number);
    OpResult stopAll();
    OpResult enableFinger(int finger_number, CommandSource source);
    OpResult enableAll(CommandSource source);
    OpResult disableFinger(int finger_number, CommandSource source);
    OpResult disableAll(CommandSource source);
    OpResult relaxFinger(int finger_number, CommandSource source);
    OpResult relaxAll(CommandSource source);
    OpResult resetFaultFinger(int finger_number, CommandSource source);
    OpResult resetAllFaults(CommandSource source);
    OpResult setSpeed(int finger_number, float speed_deg_s, float accel_deg_s2, float jerk_deg_s3,
                      bool has_accel, bool has_jerk, CommandSource source);
    OpResult setProfile(int finger_number, MotionProfile profile, CommandSource source);
    OpResult setGripProfile(int finger_number, GripProfile profile, CommandSource source);

    // --- Calibration -------------------------------------------------------
    OpResult calibrateOpen(int finger_number, CommandSource source);
    OpResult calibrateClosed(int finger_number, CommandSource source);
    OpResult calibrateLimits(int finger_number, float min_deg, float max_deg, CommandSource source);
    OpResult calibrateCurrentBaseline(int finger_number, CommandSource source);
    OpResult setForceCalibration(int finger_number, float newton_per_amp, float offset_n, CommandSource source);
    OpResult clearForceCalibration(int finger_number, CommandSource source);

    // --- Gestures and poses -------------------------------------------------
    OpResult savePose(const char* name, CommandSource source);
    OpResult loadPose(const char* name, CommandSource source, uint32_t now_ms);
    OpResult deletePose(const char* name, CommandSource source);
    OpResult playGesture(const char* name, CommandSource source, uint32_t now_ms);
    bool gesturePlaying() const { return gesture_playing_; }
    const char* activeGestureName() const { return gesture_playing_ ? active_gesture_.name : ""; }
    const GestureLibrary& gestures() const { return gestures_; }

    // --- Queries -----------------------------------------------------------
    bool fingerAvailable(uint8_t index) const { return index < kCount && available_[index]; }
    bool fingerConfigured(uint8_t index) const { return index < kCount && configured_[index]; }
    bool autoAttached(uint8_t index) const { return index < kCount && auto_attached_[index]; }
    bool manualSelected(uint8_t index) const { return index < kCount && manual_selected_[index]; }
    uint8_t availableCount() const;
    uint8_t configuredCount() const;
    FingerSelectMode fingerSelectMode() const { return finger_select_mode_; }
    const FingerController& finger(uint8_t index) const { return fingers_[index]; }
    const FingerConfig* config(uint8_t index) const { return &configs_[index]; }
    uint32_t lastMotionMs(CommandSource source) const;

    OpResult setFingerSelectMode(FingerSelectMode mode, CommandSource source, uint32_t now_ms);
    OpResult setFingerSelection(const bool selected[kCount], CommandSource source, uint32_t now_ms);
    OpResult rescanFingers(CommandSource source, uint32_t now_ms);

    void setAuxInput(uint8_t index, bool high);
    void setAuxInput(uint8_t index, bool high, uint32_t now_ms);
    bool auxInput(uint8_t index) const { return index < kCount ? aux_inputs_[index] : false; }
    bool limitTriggered(uint8_t index) const { return index < kCount && limit_triggered_[index]; }
    int8_t limitHitDirection(uint8_t index) const { return index < kCount ? limit_hit_dir_[index] : 0; }

    // Fixed-size event queue. Returns false when empty.
    bool popEvent(HandEvent& out);

  private:
    ServoManager servos_;
    FingerController fingers_[kCount];
    FingerConfig configs_[kCount];
    bool available_[kCount];
    ControlArbiter arbiter_;
    SafetyManager safety_;
    GestureLibrary gestures_;

    Gesture active_gesture_;
    bool gesture_playing_;
    uint8_t gesture_keyframe_;
    uint32_t gesture_keyframe_start_ms_;

    bool camera_link_lost_;
    bool aux_inputs_[kCount];
    bool configured_[kCount]{};
    bool auto_attached_[kCount]{};
    bool manual_selected_[kCount]{};
    FingerSelectMode finger_select_mode_ = FingerSelectMode::MANUAL;
    bool left_home_switch_[kCount]{};
    bool limit_triggered_[kCount]{};
    int8_t limit_hit_dir_[kCount]{};
    int8_t last_motion_dir_[kCount]{};
    float prev_position_[kCount]{};
    uint32_t last_now_ms_ = 0;
    bool prev_contact_[kCount];
    bool prev_warning_[kCount];
    bool prev_fault_[kCount];

    HandEvent events_[kEventCapacity];
    uint8_t event_head_;
    uint8_t event_tail_;
    uint8_t event_count_;

    uint32_t last_motion_ms_[6];

    // Helpers
    OpResult requireMotion(CommandSource source, bool camera, uint32_t now_ms);
    OpResult requireFinger(int finger_number, uint8_t& index) const;
    static const char* fingerNumberError(int finger_number);
    OpResult applyAllOpenClose(bool open, CommandSource source, uint32_t now_ms);
    OpResult applyFractions(const float fractions[kCount], uint32_t now_ms);
    void stopAllInternal();
    void noteAcceptedCameraCommand(uint32_t now_ms);
    void handleCameraWatchdog(uint32_t now_ms);
    void handleGesturePlayback(uint32_t now_ms);
    void recomputeAvailability(uint32_t now_ms, bool emit_events);
    bool limitBlocksMove(uint8_t index, float target_deg) const;
    int8_t inferLimitDirection(uint8_t index) const;
    void pushEvent(HandEventType type, uint8_t finger, uint32_t now_ms, const char* message);
    void resetEvents();
};
