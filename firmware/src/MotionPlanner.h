// Per-finger trajectory generator. One instance owns one finger's motion state.
// The planner is time-step driven and never blocks.
#pragma once

#include "types.h"

class MotionPlanner {
  public:
    MotionPlanner();

    // Reset position and velocity. Limits are absolute values in degrees.
    void configure(float position_deg, float max_speed_deg_s, float max_accel_deg_s2,
                   float max_jerk_deg_s3, MotionProfile profile);

    void setLimits(float max_speed_deg_s, float max_accel_deg_s2, float max_jerk_deg_s3);
    void setProfile(MotionProfile profile);
    void setPositionLimits(float min_deg, float max_deg);

    // Sets the goal. The value is clamped to the planner's position limits.
    // The trajectory starts from the current reference position and velocity.
    void setTarget(float target_deg);

    // Freeze at the current reference position and clear velocity/acceleration.
    void stop();

    // Cancel motion and jump the reference to a position (used at boot or after
    // calibration; callers must validate the value first).
    void snapTo(float position_deg);

    // Advance by dt_s seconds. Returns the new reference position in degrees.
    float update(float dt_s);

    float position() const { return position_; }
    float velocity() const { return velocity_; }
    float acceleration() const { return acceleration_; }
    float target() const { return target_; }
    float maxSpeed() const { return max_speed_; }
    float maxAccel() const { return max_accel_; }
    float maxJerk() const { return max_jerk_; }
    float minPosition() const { return min_position_; }
    float maxPosition() const { return max_position_; }
    MotionProfile profile() const { return profile_; }
    bool isMoving() const;
    bool atTarget() const;

  private:
    float position_;
    float velocity_;
    float acceleration_;
    float target_;
    float max_speed_;
    float max_accel_;
    float max_jerk_;
    float min_position_;
    float max_position_;
    MotionProfile profile_;

    float updateLinear(float dt, float error);
    float updateTrapezoid(float dt, float error);
    float updateSCurve(float dt, float error);
};
