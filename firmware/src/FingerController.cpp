#include "FingerController.h"

#include <cmath>

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

FingerController::FingerController()
    : servos_(nullptr),
      output_index_(0),
      enabled_(false),
      relaxed_(true),
      fault_(false),
      open_calibrated_(false),
      closed_calibrated_(false),
      speed_base_deg_s_(0.0f),
      accel_base_deg_s2_(0.0f),
      jerk_base_deg_s3_(0.0f),
      grip_profile_(GripProfile::NORMAL) {}

bool FingerController::begin(const FingerConfig& config, ServoManager* servos) {
    if (servos == nullptr || config.id < 1 || config.id > ServoManager::kMaxOutputs) return false;
    cfg_ = config;
    servos_ = servos;
    output_index_ = static_cast<uint8_t>(config.id - 1);
    if (!servos_->isValid(output_index_)) return false;
    planner_.configure(cfg_.open_angle_deg, cfg_.default_speed_deg_s, cfg_.default_accel_deg_s2,
                       cfg_.default_jerk_deg_s3, cfg_.default_profile);
    planner_.setPositionLimits(cfg_.min_angle_deg, cfg_.max_angle_deg);
    current_.configure(cfg_);
    speed_base_deg_s_ = cfg_.default_speed_deg_s;
    accel_base_deg_s2_ = cfg_.default_accel_deg_s2;
    jerk_base_deg_s3_ = cfg_.default_jerk_deg_s3;
    enabled_ = false;
    relaxed_ = true;
    fault_ = false;
    open_calibrated_ = false;
    closed_calibrated_ = false;
    grip_profile_ = GripProfile::NORMAL;
    applyEffectiveLimits();
    return true;
}

OpResult FingerController::requireMovable() const {
    if (fault_) return OpResult::failure(ResultCode::FAULT_ACTIVE);
    if (!enabled_ || relaxed_) return OpResult::failure(ResultCode::DISABLED_STATE);
    return OpResult::success();
}

float FingerController::gripSpeedScale() const {
    switch (grip_profile_) {
        case GripProfile::GENTLE: return 0.50f;
        case GripProfile::NORMAL: return 0.80f;
        case GripProfile::FIRM: return 1.00f;
    }
    return 0.80f;
}

float FingerController::gripCurrentScale() const {
    // These scale only the configured protection thresholds. They are never a
    // command to increase torque or servo effort.
    switch (grip_profile_) {
        case GripProfile::GENTLE: return 0.60f;
        case GripProfile::NORMAL: return 0.80f;
        case GripProfile::FIRM: return 0.95f;
    }
    return 0.80f;
}

void FingerController::applyEffectiveLimits() {
    const float s = gripSpeedScale();
    planner_.setLimits(speed_base_deg_s_ * s, accel_base_deg_s2_ * s, jerk_base_deg_s3_ * s);
    current_.setCurrentLimitScale(gripCurrentScale());
}

OpResult FingerController::setPosition(float angle_deg) {
    OpResult check = requireMovable();
    if (!check.ok()) return check;
    if (!std::isfinite(angle_deg)) return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    if (angle_deg < cfg_.min_angle_deg || angle_deg > cfg_.max_angle_deg) {
        return OpResult::failure(ResultCode::OUT_OF_RANGE);
    }
    planner_.setTarget(angle_deg);
    return OpResult::success(angle_deg);
}

OpResult FingerController::jog(float delta_deg) {
    OpResult check = requireMovable();
    if (!check.ok()) return check;
    if (!std::isfinite(delta_deg)) return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    if (std::fabs(delta_deg) > 180.0f) return OpResult::failure(ResultCode::OUT_OF_RANGE);
    // Jogging is allowed to reach a limit; it clamps rather than faults.
    const float goal = clampf(planner_.target() + delta_deg, cfg_.min_angle_deg, cfg_.max_angle_deg);
    planner_.setTarget(goal);
    return OpResult::success(goal);
}

OpResult FingerController::open() { return setPosition(cfg_.open_angle_deg); }
OpResult FingerController::close() { return setPosition(cfg_.closed_angle_deg); }

void FingerController::stop() {
    planner_.stop();
}

OpResult FingerController::enable() {
    if (fault_) return OpResult::failure(ResultCode::FAULT_ACTIVE);
    enabled_ = true;
    relaxed_ = false;
    if (!writeCurrentPulse()) {
        enabled_ = false;
        relaxed_ = true;
        return OpResult::failure(ResultCode::NOT_READY);
    }
    return OpResult::success(planner_.position());
}

void FingerController::disable() {
    planner_.stop();
    enabled_ = false;
    // Leave the pulse output attached: the servo holds its present reference.
}

void FingerController::relax() {
    planner_.stop();
    enabled_ = false;
    relaxed_ = true;
    if (servos_ != nullptr) servos_->detach(output_index_);
}

OpResult FingerController::setSpeed(float speed_deg_s) {
    OpResult check = requireMovable();
    if (!check.ok()) return check;
    if (!std::isfinite(speed_deg_s) || speed_deg_s <= 0.0f) {
        return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    }
    if (speed_deg_s > cfg_.max_speed_deg_s) return OpResult::failure(ResultCode::OUT_OF_RANGE);
    speed_base_deg_s_ = speed_deg_s;
    applyEffectiveLimits();
    return OpResult::success(speed_deg_s);
}

OpResult FingerController::setSpeed(float speed_deg_s, float accel_deg_s2, float jerk_deg_s3) {
    OpResult check = requireMovable();
    if (!check.ok()) return check;
    if (!std::isfinite(speed_deg_s) || !std::isfinite(accel_deg_s2) || !std::isfinite(jerk_deg_s3) ||
        speed_deg_s <= 0.0f || accel_deg_s2 <= 0.0f || jerk_deg_s3 <= 0.0f) {
        return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    }
    if (speed_deg_s > cfg_.max_speed_deg_s || accel_deg_s2 > cfg_.max_accel_deg_s2 ||
        jerk_deg_s3 > cfg_.max_jerk_deg_s3) {
        return OpResult::failure(ResultCode::OUT_OF_RANGE);
    }
    speed_base_deg_s_ = speed_deg_s;
    accel_base_deg_s2_ = accel_deg_s2;
    jerk_base_deg_s3_ = jerk_deg_s3;
    applyEffectiveLimits();
    return OpResult::success(speed_deg_s);
}

OpResult FingerController::setProfile(MotionProfile profile) {
    OpResult check = requireMovable();
    if (!check.ok()) return check;
    planner_.setProfile(profile);
    return OpResult::success();
}

OpResult FingerController::setGripProfile(GripProfile profile) {
    grip_profile_ = profile;
    applyEffectiveLimits();
    return OpResult::success();
}

bool FingerController::writeCurrentPulse() {
    if (servos_ == nullptr || relaxed_) return true;
    return servos_->writeAngle(output_index_, planner_.position());
}

bool FingerController::update(float dt_s, uint16_t raw_adc, uint32_t now_ms) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) return true;
    const bool was_fault = fault_;
    const bool moving = enabled_ && !fault_ && planner_.isMoving();

    current_.update(raw_adc, dt_s, moving, now_ms);
    if (current_.overcurrentFault() && !was_fault) {
        // Safe reaction: stop the trajectory at the present reference and
        // keep the output attached. Do NOT detach power or raise effort.
        planner_.stop();
        enabled_ = false;
        fault_ = true;
    }
    if (fault_) return true;  // hold pulse written below if attached

    if (enabled_ && !relaxed_) {
        planner_.update(dt_s);
    }
    return writeCurrentPulse();
}

OpResult FingerController::calibrateOpenHere() {
    if (!calibration::angleInRange(cfg_, planner_.position())) {
        return OpResult::failure(ResultCode::LIMIT_VIOLATION);
    }
    cfg_.open_angle_deg = planner_.position();
    open_calibrated_ = true;
    return OpResult::success(cfg_.open_angle_deg);
}

OpResult FingerController::calibrateClosedHere() {
    if (!calibration::angleInRange(cfg_, planner_.position())) {
        return OpResult::failure(ResultCode::LIMIT_VIOLATION);
    }
    cfg_.closed_angle_deg = planner_.position();
    closed_calibrated_ = true;
    return OpResult::success(cfg_.closed_angle_deg);
}

OpResult FingerController::setLimits(float min_deg, float max_deg) {
    if (!std::isfinite(min_deg) || !std::isfinite(max_deg)) {
        return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    }
    if (!calibration::validMechanical(cfg_, min_deg, max_deg, cfg_.open_angle_deg, cfg_.closed_angle_deg)) {
        return OpResult::failure(ResultCode::LIMIT_VIOLATION);
    }
    cfg_.min_angle_deg = min_deg;
    cfg_.max_angle_deg = max_deg;
    planner_.setPositionLimits(min_deg, max_deg);
    return OpResult::success();
}

OpResult FingerController::calibrateCurrentBaseline() {
    current_.resetBaselineToCurrent();
    return OpResult::success(current_.baselineCurrent());
}

OpResult FingerController::setForceCalibration(float newton_per_amp, float offset_n) {
    if (!std::isfinite(newton_per_amp) || !std::isfinite(offset_n) || newton_per_amp <= 0.0f) {
        return OpResult::failure(ResultCode::INVALID_ARGUMENT);
    }
    current_.setForceCalibration(newton_per_amp, offset_n);
    return OpResult::success(newton_per_amp);
}

void FingerController::clearForceCalibration() { current_.clearForceCalibration(); }

OpResult FingerController::resetFault() {
    if (!fault_) return OpResult::success();
    if (!current_.resetFault()) return OpResult::failure(ResultCode::FAULT_ACTIVE);
    fault_ = false;
    enabled_ = false;  // operator must explicitly enable again
    planner_.stop();
    return OpResult::success();
}

FingerStatus FingerController::getStatus() const {
    FingerStatus s{};
    s.id = cfg_.id;
    s.name = cfg_.name;
    s.enabled = enabled_;
    s.relaxed = relaxed_;
    s.fault = fault_;
    s.calibrated = isCalibrated();
    s.open_calibrated = open_calibrated_;
    s.closed_calibrated = closed_calibrated_;
    s.baseline_calibrated = current_.baselineCalibrated();
    s.contact = current_.contactDetected();
    s.warning = current_.overcurrentWarning();
    s.moving = planner_.isMoving();
    s.grip_profile = grip_profile_;
    s.target_position = planner_.target();
    s.commanded_position = planner_.position();
    s.current = current_.current();
    s.peak_current = current_.peakCurrent();
    s.raw_adc = static_cast<float>(current_.rawAdc());
    s.filtered_adc = current_.filteredAdc();
    s.shunt_voltage = current_.shuntVoltage();
    s.baseline_current = current_.baselineCurrent();
    s.idle_current = current_.idleCurrent();
    s.movement_current = current_.movementCurrent();
    s.deviation = current_.deviation();
    s.load_level = current_.loadLevel();
    s.force_calibrated = current_.forceCalibrated();
    s.force_n = current_.estimatedForceN();
    s.speed_limit = getSpeedLimit();
    s.max_current_limit = current_.maxCurrent();
    s.profile = planner_.profile();
    return s;
}
