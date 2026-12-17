#include "HandController.h"

#include <cmath>
#include <cstring>

namespace {
void copyText(char* dst, size_t size, const char* src) {
    if (size == 0) return;
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    std::strncpy(dst, src, size - 1);
    dst[size - 1] = '\0';
}

bool fingerControllable(const FingerController& f) {
    return f.isEnabled() && !f.hasFault() && !f.isRelaxed();
}
}  // namespace

HandController::HandController()
    : gesture_playing_(false),
      gesture_keyframe_(0),
      gesture_keyframe_start_ms_(0),
      camera_link_lost_(false),
      event_head_(0),
      event_tail_(0),
      event_count_(0) {
    for (uint8_t i = 0; i < kCount; ++i) {
        available_[i] = false;
        aux_inputs_[i] = false;
        prev_contact_[i] = false;
        prev_warning_[i] = false;
        prev_fault_[i] = false;
    }
    for (uint8_t i = 0; i < 6; ++i) last_motion_ms_[i] = 0;
    std::memset(&active_gesture_, 0, sizeof(active_gesture_));
    resetEvents();
}

void HandController::resetEvents() {
    event_head_ = 0;
    event_tail_ = 0;
    event_count_ = 0;
}

bool HandController::begin(IPwmOutput* outputs[kCount], const FingerConfig* configs) {
    arbiter_.begin(OperatingMode::SAFE);
    safety_.begin(0, hw::kCameraCommandTimeoutMs);
    gestures_.begin();
    gesture_playing_ = false;
    camera_link_lost_ = false;
    resetEvents();
    for (uint8_t i = 0; i < 6; ++i) last_motion_ms_[i] = 0;

    bool all_ok = true;
    for (uint8_t i = 0; i < kCount; ++i) {
        available_[i] = false;
        prev_contact_[i] = false;
        prev_warning_[i] = false;
        prev_fault_[i] = false;
        if (configs == nullptr || outputs == nullptr || outputs[i] == nullptr) {
            all_ok = false;
            continue;
        }
        configs_[i] = configs[i];
        if (configs_[i].id != static_cast<uint8_t>(i + 1) || !finger_config::validate(configs_[i])) {
            all_ok = false;
            continue;
        }
        servos_.configure(i, &configs_[i], outputs[i]);
        if (!servos_.isValid(i) || !fingers_[i].begin(configs_[i], &servos_)) {
            all_ok = false;
            continue;
        }
        available_[i] = true;
    }
    return all_ok;
}

uint8_t HandController::availableCount() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (available_[i]) ++n;
    }
    return n;
}

OpResult HandController::requireFinger(int finger_number, uint8_t& index) const {
    if (finger_number < 1 || finger_number > kCount) return OpResult::failure(ResultCode::UNKNOWN_FINGER);
    index = static_cast<uint8_t>(finger_number - 1);
    if (!available_[index]) return OpResult::failure(ResultCode::NOT_READY);
    return OpResult::success();
}

const char* HandController::fingerNumberError(int finger_number) {
    return (finger_number < 1 || finger_number > kCount) ? "UNKNOWN_FINGER" : "FINGER_NOT_READY";
}

OpResult HandController::requireMotion(CommandSource source, bool /*camera*/, uint32_t now_ms) {
    if (safety_.emergencyStopLatched()) return OpResult::failure(ResultCode::FAULT_ACTIVE);
    if (!arbiter_.allows(source, CommandClass::MOTION)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    last_motion_ms_[static_cast<uint8_t>(source)] = now_ms;
    return OpResult::success();
}

void HandController::noteAcceptedCameraCommand(uint32_t now_ms) {
    if (arbiter_.mode() != OperatingMode::CAMERA) return;
    if (camera_link_lost_) {
        camera_link_lost_ = false;
        pushEvent(HandEventType::CAMERA_LINK_RESTORED, 0, now_ms, "camera control restored");
    }
    safety_.noteCameraCommand(now_ms);
}

void HandController::stopAllInternal() {
    for (uint8_t i = 0; i < kCount; ++i) {
        if (available_[i]) fingers_[i].stop();
    }
    gesture_playing_ = false;
}

OpResult HandController::setMode(OperatingMode mode, CommandSource source, uint32_t now_ms) {
    if (!arbiter_.canSwitchMode(source)) return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    if (safety_.emergencyStopLatched() && mode != OperatingMode::SAFE) {
        return OpResult::failure(ResultCode::FAULT_ACTIVE);
    }
    if (mode == arbiter_.mode()) return OpResult::success();

    stopAllInternal();
    arbiter_.setModeRaw(mode);
    if (mode == OperatingMode::CAMERA) {
        camera_link_lost_ = false;
        safety_.resetCameraWatchdog(now_ms);
    }
    char msg[64];
    std::strncpy(msg, "mode -> ", sizeof(msg) - 1);
    std::strncat(msg, toString(mode), sizeof(msg) - std::strlen(msg) - 1);
    pushEvent(HandEventType::MODE_CHANGE, 0, now_ms, msg);
    return OpResult::success();
}

OpResult HandController::emergencyStop(CommandSource /*source*/, const char* reason, uint32_t now_ms) {
    const bool was_latched = safety_.emergencyStopLatched();
    safety_.latchEmergencyStop(reason, now_ms);
    stopAllInternal();
    for (uint8_t i = 0; i < kCount; ++i) {
        if (available_[i]) fingers_[i].disable();  // stop; output stays attached
    }
    arbiter_.setModeRaw(OperatingMode::SAFE);
    camera_link_lost_ = false;
    if (!was_latched) {
        pushEvent(HandEventType::ESTOP, 0, now_ms,
                  reason != nullptr && reason[0] != '\0' ? reason : "emergency stop");
    }
    return OpResult::success();
}

OpResult HandController::clearEmergencyStop(CommandSource source, uint32_t now_ms) {
    if (source != CommandSource::MANUAL && source != CommandSource::SYSTEM) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    if (!safety_.emergencyStopLatched()) return OpResult::success();
    for (uint8_t i = 0; i < kCount; ++i) {
        if (available_[i] && fingers_[i].hasFault()) {
            return OpResult::failure(ResultCode::FAULT_ACTIVE);
        }
    }
    safety_.clearEmergencyStop();
    // Stay in SAFE mode; the operator must choose a mode explicitly.
    pushEvent(HandEventType::ESTOP_CLEARED, 0, now_ms, "emergency stop cleared");
    return OpResult::success();
}

OpResult HandController::setCameraLossBehavior(CameraLossBehavior behavior, CommandSource source) {
    if (source != CommandSource::MANUAL && source != CommandSource::SYSTEM) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    safety_.setCameraLossBehavior(behavior);
    return OpResult::success();
}

OpResult HandController::setPosition(int finger_number, float angle_deg, CommandSource source, uint32_t now_ms) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    r = requireMotion(source, true, now_ms);
    if (!r.ok()) return r;

    r = fingers_[index].setPosition(angle_deg);
    if (r.ok() && source == CommandSource::CAMERA) noteAcceptedCameraCommand(now_ms);
    return r;
}

OpResult HandController::setPositions(const float angles_deg[kCount], CommandSource source, uint32_t now_ms) {
    if (angles_deg == nullptr) return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    OpResult r = requireMotion(source, true, now_ms);
    if (!r.ok()) return r;

    // Validate every configured finger first so a bad element cannot be
    // silently skipped while the others move.
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i]) continue;
        const float a = angles_deg[i];
        if (!std::isfinite(a)) return OpResult::failure(ResultCode::INVALID_ARGUMENT);
        if (a < configs_[i].min_angle_deg || a > configs_[i].max_angle_deg) {
            return OpResult::failure(ResultCode::OUT_OF_RANGE);
        }
    }

    uint8_t applied = 0;
    ResultCode first_failure = ResultCode::OK;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i] || !fingerControllable(fingers_[i])) {
            if (first_failure == ResultCode::OK) {
                first_failure = fingers_[i].hasFault() ? ResultCode::FAULT_ACTIVE : ResultCode::DISABLED_STATE;
            }
            continue;
        }
        const OpResult fr = fingers_[i].setPosition(angles_deg[i]);
        if (fr.ok()) {
            ++applied;
        } else if (first_failure == ResultCode::OK) {
            first_failure = fr.code;
        }
    }
    if (applied == 0) {
        return OpResult::failure(first_failure != ResultCode::OK ? first_failure : ResultCode::NOT_READY);
    }
    if (source == CommandSource::CAMERA) noteAcceptedCameraCommand(now_ms);
    return OpResult::success(static_cast<float>(applied));
}

OpResult HandController::jog(int finger_number, float delta_deg, CommandSource source, uint32_t now_ms) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    r = requireMotion(source, true, now_ms);
    if (!r.ok()) return r;
    r = fingers_[index].jog(delta_deg);
    if (r.ok() && source == CommandSource::CAMERA) noteAcceptedCameraCommand(now_ms);
    return r;
}

OpResult HandController::openFinger(int finger_number, CommandSource source, uint32_t now_ms) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    return setPosition(finger_number, configs_[index].open_angle_deg, source, now_ms);
}

OpResult HandController::closeFinger(int finger_number, CommandSource source, uint32_t now_ms) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    return setPosition(finger_number, configs_[index].closed_angle_deg, source, now_ms);
}

OpResult HandController::applyAllOpenClose(bool open, CommandSource source, uint32_t now_ms) {
    OpResult r = requireMotion(source, false, now_ms);
    if (!r.ok()) return r;
    uint8_t applied = 0;
    ResultCode first_failure = ResultCode::OK;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i] || !fingerControllable(fingers_[i])) {
            if (first_failure == ResultCode::OK) {
                first_failure = fingers_[i].hasFault() ? ResultCode::FAULT_ACTIVE : ResultCode::DISABLED_STATE;
            }
            continue;
        }
        const OpResult fr = open ? fingers_[i].open() : fingers_[i].close();
        if (fr.ok()) {
            ++applied;
        } else if (first_failure == ResultCode::OK) {
            first_failure = fr.code;
        }
    }
    if (applied == 0) {
        return OpResult::failure(first_failure != ResultCode::OK ? first_failure : ResultCode::NOT_READY);
    }
    if (source == CommandSource::CAMERA) noteAcceptedCameraCommand(now_ms);
    return OpResult::success(static_cast<float>(applied));
}

OpResult HandController::openAll(CommandSource source, uint32_t now_ms) {
    return applyAllOpenClose(true, source, now_ms);
}

OpResult HandController::closeAll(CommandSource source, uint32_t now_ms) {
    return applyAllOpenClose(false, source, now_ms);
}

OpResult HandController::stopFinger(int finger_number) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    fingers_[index].stop();
    if (arbiter_.mode() == OperatingMode::GESTURE) gesture_playing_ = false;
    return OpResult::success();
}

OpResult HandController::stopAll() {
    stopAllInternal();
    return OpResult::success();
}

OpResult HandController::enableFinger(int finger_number, CommandSource source) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    if (!arbiter_.allows(source, CommandClass::ENABLE)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::WRONG_MODE
                                                                 : ResultCode::SOURCE_NOT_ALLOWED);
    }
    return fingers_[index].enable();
}

OpResult HandController::enableAll(CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::ENABLE)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::WRONG_MODE
                                                                 : ResultCode::SOURCE_NOT_ALLOWED);
    }
    uint8_t enabled = 0;
    ResultCode first_failure = ResultCode::OK;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i]) continue;
        const OpResult r = fingers_[i].enable();
        if (r.ok()) {
            ++enabled;
        } else if (first_failure == ResultCode::OK) {
            first_failure = r.code;
        }
    }
    if (enabled == 0) {
        return OpResult::failure(first_failure != ResultCode::OK ? first_failure : ResultCode::NOT_READY);
    }
    return OpResult::success(static_cast<float>(enabled));
}

OpResult HandController::disableFinger(int finger_number, CommandSource source) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    fingers_[index].disable();
    return OpResult::success();
}

OpResult HandController::disableAll(CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    for (uint8_t i = 0; i < kCount; ++i) {
        if (available_[i]) fingers_[i].disable();
    }
    return OpResult::success();
}

OpResult HandController::relaxFinger(int finger_number, CommandSource source) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    fingers_[index].relax();
    return OpResult::success();
}

OpResult HandController::relaxAll(CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    gesture_playing_ = false;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (available_[i]) fingers_[i].relax();
    }
    return OpResult::success();
}

OpResult HandController::resetFaultFinger(int finger_number, CommandSource source) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    return fingers_[index].resetFault();
}

OpResult HandController::resetAllFaults(CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    ResultCode worst = ResultCode::OK;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i]) continue;
        const OpResult r = fingers_[i].resetFault();
        if (!r.ok()) worst = r.code;
    }
    return worst == ResultCode::OK ? OpResult::success() : OpResult::failure(worst);
}

OpResult HandController::setSpeed(int finger_number, float speed_deg_s, float accel_deg_s2,
                                 float jerk_deg_s3, bool has_accel, bool has_jerk, CommandSource source) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    if (has_accel != has_jerk) return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    if (has_accel && has_jerk) return fingers_[index].setSpeed(speed_deg_s, accel_deg_s2, jerk_deg_s3);
    return fingers_[index].setSpeed(speed_deg_s);
}

OpResult HandController::setProfile(int finger_number, MotionProfile profile, CommandSource source) {
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    if (!arbiter_.allows(source, CommandClass::MAINTENANCE)) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    return fingers_[index].setProfile(profile);
}

OpResult HandController::setGripProfile(int finger_number, GripProfile profile, CommandSource source) {
    if (source != CommandSource::MANUAL && source != CommandSource::SYSTEM) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    if (finger_number == 0) {
        uint8_t applied = 0;
        for (uint8_t i = 0; i < kCount; ++i) {
            if (!available_[i]) continue;
            fingers_[i].setGripProfile(profile);
            ++applied;
        }
        return applied > 0 ? OpResult::success(static_cast<float>(applied)) : OpResult::failure(ResultCode::NOT_READY);
    }
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    return fingers_[index].setGripProfile(profile);
}

OpResult HandController::calibrateOpen(int finger_number, CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::CALIBRATION)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    r = fingers_[index].calibrateOpenHere();
    if (r.ok()) configs_[index] = fingers_[index].config();
    return r;
}

OpResult HandController::calibrateClosed(int finger_number, CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::CALIBRATION)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    r = fingers_[index].calibrateClosedHere();
    if (r.ok()) configs_[index] = fingers_[index].config();
    return r;
}

OpResult HandController::calibrateLimits(int finger_number, float min_deg, float max_deg,
                                         CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::CALIBRATION)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    r = fingers_[index].setLimits(min_deg, max_deg);
    if (r.ok()) configs_[index] = fingers_[index].config();
    return r;
}

OpResult HandController::calibrateCurrentBaseline(int finger_number, CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::CALIBRATION)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    if (fingers_[index].isMoving()) return OpResult::failure(ResultCode::BUSY);
    return fingers_[index].calibrateCurrentBaseline();
}

OpResult HandController::setForceCalibration(int finger_number, float newton_per_amp, float offset_n,
                                            CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::CALIBRATION)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    return fingers_[index].setForceCalibration(newton_per_amp, offset_n);
}

OpResult HandController::clearForceCalibration(int finger_number, CommandSource source) {
    if (!arbiter_.allows(source, CommandClass::CALIBRATION)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    uint8_t index = 0;
    OpResult r = requireFinger(finger_number, index);
    if (!r.ok()) return r;
    fingers_[index].clearForceCalibration();
    return OpResult::success();
}

OpResult HandController::applyFractions(const float fractions[kCount], uint32_t now_ms) {
    (void)now_ms;
    uint8_t applied = 0;
    ResultCode first_failure = ResultCode::OK;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i] || !fingerControllable(fingers_[i])) {
            if (first_failure == ResultCode::OK) {
                first_failure = fingers_[i].hasFault() ? ResultCode::FAULT_ACTIVE : ResultCode::DISABLED_STATE;
            }
            continue;
        }
        const float angle = calibration::fractionToAngle(configs_[i], fractions[i]);
        const OpResult r = fingers_[i].setPosition(angle);
        if (r.ok()) {
            ++applied;
        } else if (first_failure == ResultCode::OK) {
            first_failure = r.code;
        }
    }
    if (applied == 0) {
        return OpResult::failure(first_failure != ResultCode::OK ? first_failure : ResultCode::NOT_READY);
    }
    return OpResult::success(static_cast<float>(applied));
}

OpResult HandController::savePose(const char* name, CommandSource source) {
    if (source != CommandSource::MANUAL && source != CommandSource::SYSTEM) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    if (!GestureLibrary::isValidName(name)) return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    float fractions[kCount] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i]) continue;
        fractions[i] = calibration::angleToFraction(configs_[i], fingers_[i].getTarget());
    }
    switch (gestures_.addSavedPose(name, fractions)) {
        case GestureAddResult::OK: return OpResult::success();
        case GestureAddResult::BUILTIN_NAME: return OpResult::failure(ResultCode::INVALID_ARGUMENT);
        case GestureAddResult::INVALID_NAME: return OpResult::failure(ResultCode::INVALID_ARGUMENT);
        case GestureAddResult::STORAGE_FULL: return OpResult::failure(ResultCode::STORAGE_FULL);
    }
    return OpResult::failure(ResultCode::INVALID_ARGUMENT);
}

OpResult HandController::loadPose(const char* name, CommandSource source, uint32_t now_ms) {
    OpResult r = requireMotion(source, source == CommandSource::CAMERA, now_ms);
    if (!r.ok()) return r;
    const Gesture* g = gestures_.find(name);
    if (g == nullptr || g->keyframe_count == 0) return OpResult::failure(ResultCode::NOT_FOUND);
    r = applyFractions(g->keyframes[0].fraction, now_ms);
    if (r.ok() && source == CommandSource::CAMERA) noteAcceptedCameraCommand(now_ms);
    return r;
}

OpResult HandController::deletePose(const char* name, CommandSource source) {
    if (source != CommandSource::MANUAL && source != CommandSource::SYSTEM) {
        return OpResult::failure(ResultCode::SOURCE_NOT_ALLOWED);
    }
    const Gesture* g = gestures_.find(name);
    if (g == nullptr) return OpResult::failure(ResultCode::NOT_FOUND);
    if (g->builtin) return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    return gestures_.removeSavedPose(name) ? OpResult::success() : OpResult::failure(ResultCode::NOT_FOUND);
}

OpResult HandController::playGesture(const char* name, CommandSource source, uint32_t now_ms) {
    if (safety_.emergencyStopLatched()) return OpResult::failure(ResultCode::FAULT_ACTIVE);
    if (!arbiter_.allows(source, CommandClass::PLAYBACK_TRIGGER)) {
        return OpResult::failure(source == CommandSource::SYSTEM ? ResultCode::SOURCE_NOT_ALLOWED
                                                                 : ResultCode::WRONG_MODE);
    }
    const Gesture* g = gestures_.find(name);
    if (g == nullptr || g->keyframe_count == 0) return OpResult::failure(ResultCode::NOT_FOUND);

    OpResult applied = applyFractions(g->keyframes[0].fraction, now_ms);
    if (!applied.ok()) return applied;

    active_gesture_ = *g;
    gesture_playing_ = true;
    gesture_keyframe_ = 0;
    gesture_keyframe_start_ms_ = now_ms;
    pushEvent(HandEventType::GESTURE_STARTED, 0, now_ms, active_gesture_.name);
    return OpResult::success();
}

void HandController::handleGesturePlayback(uint32_t now_ms) {
    if (!gesture_playing_) return;
    if (active_gesture_.keyframe_count == 0) {
        gesture_playing_ = false;
        return;
    }
    const GestureKeyframe& current = active_gesture_.keyframes[gesture_keyframe_];
    if (static_cast<uint32_t>(now_ms - gesture_keyframe_start_ms_) < current.duration_ms) return;

    if (static_cast<uint8_t>(gesture_keyframe_ + 1) < active_gesture_.keyframe_count) {
        ++gesture_keyframe_;
        gesture_keyframe_start_ms_ = now_ms;
        applyFractions(active_gesture_.keyframes[gesture_keyframe_].fraction, now_ms);
    } else {
        gesture_playing_ = false;
        pushEvent(HandEventType::GESTURE_FINISHED, 0, now_ms, active_gesture_.name);
    }
}

void HandController::handleCameraWatchdog(uint32_t now_ms) {
    if (arbiter_.mode() != OperatingMode::CAMERA) return;
    if (safety_.cameraTimedOut(now_ms) && !camera_link_lost_) {
        camera_link_lost_ = true;
        if (safety_.cameraLossBehavior() == CameraLossBehavior::STOP_MOTION) stopAllInternal();
        // HOLD_LAST_POSITION leaves the targets untouched: each finger finishes
        // its current trajectory and then holds the last commanded position.
        pushEvent(HandEventType::CAMERA_LINK_LOST, 0, now_ms, "camera command timeout");
    }
}

void HandController::update(float dt_s, const uint16_t raw_adc[kCount], uint32_t now_ms) {
    if (raw_adc == nullptr) return;
    for (uint8_t i = 0; i < kCount; ++i) {
        if (!available_[i]) continue;
        fingers_[i].update(dt_s, raw_adc[i], now_ms);
        const FingerStatus st = fingers_[i].getStatus();
        if (st.fault && !prev_fault_[i]) {
            pushEvent(HandEventType::FINGER_FAULT, static_cast<uint8_t>(i + 1), now_ms, "overcurrent fault");
        }
        if (st.warning && !prev_warning_[i]) {
            pushEvent(HandEventType::FINGER_WARNING, static_cast<uint8_t>(i + 1), now_ms, "overcurrent warning");
        }
        if (st.contact && !prev_contact_[i]) {
            pushEvent(HandEventType::CONTACT_ON, static_cast<uint8_t>(i + 1), now_ms, "contact detected");
        } else if (!st.contact && prev_contact_[i]) {
            pushEvent(HandEventType::CONTACT_OFF, static_cast<uint8_t>(i + 1), now_ms, "contact released");
        }
        prev_fault_[i] = st.fault;
        prev_warning_[i] = st.warning;
        prev_contact_[i] = st.contact;
    }
    handleCameraWatchdog(now_ms);
    handleGesturePlayback(now_ms);
}

uint32_t HandController::lastMotionMs(CommandSource source) const {
    const uint8_t idx = static_cast<uint8_t>(source);
    return idx < 6 ? last_motion_ms_[idx] : 0;
}

void HandController::setAuxInput(uint8_t index, bool high) {
    if (index < kCount) aux_inputs_[index] = high;
}

void HandController::pushEvent(HandEventType type, uint8_t finger, uint32_t now_ms, const char* message) {
    if (event_count_ >= kEventCapacity) return;  // drop newest when full
    HandEvent& e = events_[event_tail_];
    e.type = type;
    e.finger = finger;
    e.timestamp_ms = now_ms;
    copyText(e.message, sizeof(e.message), message);
    event_tail_ = static_cast<uint8_t>((event_tail_ + 1) % kEventCapacity);
    ++event_count_;
}

bool HandController::popEvent(HandEvent& out) {
    if (event_count_ == 0) return false;
    out = events_[event_head_];
    event_head_ = static_cast<uint8_t>((event_head_ + 1) % kEventCapacity);
    --event_count_;
    return true;
}
