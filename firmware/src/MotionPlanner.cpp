#include "MotionPlanner.h"

#include <cmath>

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float signf(float v) { return v > 0.0f ? 1.0f : (v < 0.0f ? -1.0f : 0.0f); }
}  // namespace

MotionPlanner::MotionPlanner()
    : position_(0.0f),
      velocity_(0.0f),
      acceleration_(0.0f),
      target_(0.0f),
      max_speed_(1.0f),
      max_accel_(1.0f),
      max_jerk_(1.0f),
      min_position_(-1.0e9f),
      max_position_(1.0e9f),
      profile_(MotionProfile::TRAPEZOID) {}

void MotionPlanner::configure(float position_deg, float max_speed_deg_s, float max_accel_deg_s2,
                              float max_jerk_deg_s3, MotionProfile profile) {
    position_ = position_deg;
    target_ = position_deg;
    velocity_ = 0.0f;
    acceleration_ = 0.0f;
    setLimits(max_speed_deg_s, max_accel_deg_s2, max_jerk_deg_s3);
    profile_ = profile;
}

void MotionPlanner::setLimits(float max_speed_deg_s, float max_accel_deg_s2, float max_jerk_deg_s3) {
    if (std::isfinite(max_speed_deg_s) && max_speed_deg_s > 0.0f) max_speed_ = max_speed_deg_s;
    if (std::isfinite(max_accel_deg_s2) && max_accel_deg_s2 > 0.0f) max_accel_ = max_accel_deg_s2;
    if (std::isfinite(max_jerk_deg_s3) && max_jerk_deg_s3 > 0.0f) max_jerk_ = max_jerk_deg_s3;
}

void MotionPlanner::setProfile(MotionProfile profile) {
    profile_ = profile;
    // A profile change must not change direction instantly.
    acceleration_ = 0.0f;
}

void MotionPlanner::setPositionLimits(float min_deg, float max_deg) {
    if (!std::isfinite(min_deg) || !std::isfinite(max_deg) || min_deg >= max_deg) return;
    min_position_ = min_deg;
    max_position_ = max_deg;
    position_ = clampf(position_, min_position_, max_position_);
    target_ = clampf(target_, min_position_, max_position_);
}

void MotionPlanner::setTarget(float target_deg) {
    if (!std::isfinite(target_deg)) return;
    target_ = clampf(target_deg, min_position_, max_position_);
}

void MotionPlanner::stop() {
    target_ = position_;
    velocity_ = 0.0f;
    acceleration_ = 0.0f;
}

void MotionPlanner::snapTo(float position_deg) {
    if (!std::isfinite(position_deg)) return;
    position_ = clampf(position_deg, min_position_, max_position_);
    target_ = position_;
    velocity_ = 0.0f;
    acceleration_ = 0.0f;
}

float MotionPlanner::update(float dt_s) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) return position_;
    // Protect against an extreme stall: never integrate more than 100 ms at once.
    if (dt_s > 0.1f) dt_s = 0.1f;

    float error = target_ - position_;
    if (std::fabs(error) < 1.0e-5f && std::fabs(velocity_) < 1.0e-4f) {
        position_ = target_;
        velocity_ = 0.0f;
        acceleration_ = 0.0f;
        return position_;
    }

    switch (profile_) {
        case MotionProfile::LINEAR: updateLinear(dt_s, error); break;
        case MotionProfile::TRAPEZOID: updateTrapezoid(dt_s, error); break;
        case MotionProfile::SCURVE: updateSCurve(dt_s, error); break;
    }

    position_ = clampf(position_, min_position_, max_position_);
    return position_;
}

// Constant-speed motion. There is no soft ramp in this profile by design; it
// is intended for jogging and precise single-step moves.
float MotionPlanner::updateLinear(float dt, float error) {
    acceleration_ = 0.0f;
    const float direction = signf(error);
    if (direction == 0.0f) {
        velocity_ = 0.0f;
        return position_;
    }
    velocity_ = direction * max_speed_;
    const float step = velocity_ * dt;
    if (std::fabs(step) >= std::fabs(error)) {
        position_ = target_;
        velocity_ = 0.0f;
    } else {
        position_ += step;
    }
    return position_;
}

// Accel-limited approach. The commanded speed is the smaller of the cruise
// speed and the speed from which the axis can still stop in the remaining
// distance: v = sqrt(2 * a * |error|). This produces a soft start, a cruise
// phase (if the move is long enough), and a soft stop without overshoot.
float MotionPlanner::updateTrapezoid(float dt, float error) {
    const float sign = signf(error);
    const float braking_speed = std::sqrt(2.0f * max_accel_ * std::fabs(error));
    const float desired_velocity = sign * (braking_speed < max_speed_ ? braking_speed : max_speed_);

    const float dv = desired_velocity - velocity_;
    const float max_dv = max_accel_ * dt;
    velocity_ += clampf(dv, -max_dv, max_dv);
    acceleration_ = 0.0f;

    const float step = velocity_ * dt;
    if (sign * step >= std::fabs(error)) {
        position_ = target_;
        velocity_ = 0.0f;
        acceleration_ = 0.0f;
    } else {
        position_ += step;
    }
    return position_;
}

// Jerk-limited approach. Velocity uses a conservative stopping-distance bound
// that allows for the time needed to build deceleration at the jerk limit:
//   v^2/(2a) + v*a/(2j) <= |error|
// Solving for v gives the bound below. Acceleration then follows the needed
// value through a jerk-limited first-order lag.
float MotionPlanner::updateSCurve(float dt, float error) {
    const float sign = signf(error);
    const float d = std::fabs(error);
    const float b = max_accel_ / (2.0f * max_jerk_);
    const float bound = max_accel_ * (std::sqrt(b * b + (2.0f * d) / max_accel_) - b);
    const float speed = bound < max_speed_ ? bound : max_speed_;
    const float desired_velocity = sign * speed;

    float desired_accel = (desired_velocity - velocity_) / dt;
    desired_accel = clampf(desired_accel, -max_accel_, max_accel_);
    const float da = clampf(desired_accel - acceleration_, -max_jerk_ * dt, max_jerk_ * dt);
    acceleration_ += da;

    // Never accelerate further past the desired cruise speed in this step.
    float next_velocity = velocity_ + acceleration_ * dt;
    if (sign > 0.0f && next_velocity > speed) {
        next_velocity = speed;
        acceleration_ = 0.0f;
    } else if (sign < 0.0f && next_velocity < -speed) {
        next_velocity = -speed;
        acceleration_ = 0.0f;
    }
    if (sign == 0.0f) {
        next_velocity = 0.0f;
        acceleration_ = 0.0f;
    }
    velocity_ = next_velocity;

    const float step = velocity_ * dt;
    if (sign * step >= d) {
        position_ = target_;
        velocity_ = 0.0f;
        acceleration_ = 0.0f;
    } else {
        position_ += step;
    }
    return position_;
}

bool MotionPlanner::isMoving() const {
    return std::fabs(target_ - position_) > 1.0e-4f || std::fabs(velocity_) > 1.0e-4f ||
           std::fabs(acceleration_) > 1.0e-3f;
}

bool MotionPlanner::atTarget() const {
    return std::fabs(target_ - position_) < 1.0e-4f && std::fabs(velocity_) < 1.0e-4f;
}
