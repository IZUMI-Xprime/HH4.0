// One independently controlled finger. Owns its config copy, trajectory,
// current monitor and PWM output reference.
#pragma once

#include <stdint.h>

#include "Calibration.h"
#include "CurrentMonitor.h"
#include "MotionPlanner.h"
#include "ServoManager.h"
#include "finger_types.h"
#include "hal.h"

struct FingerStatus {
    uint8_t id;
    const char* name;
    bool enabled;
    bool relaxed;
    bool fault;
    bool calibrated;
    bool open_calibrated;
    bool closed_calibrated;
    bool baseline_calibrated;
    bool contact;
    bool warning;
    bool moving;
    GripProfile grip_profile;

    float target_position;     // last requested angle
    float commanded_position;  // current trajectory reference sent to PWM
    float current;
    float peak_current;
    float raw_adc;
    float filtered_adc;
    float shunt_voltage;
    float baseline_current;
    float idle_current;
    float movement_current;
    float deviation;
    float load_level;          // 0..1 estimated load, NOT newtons
    bool force_calibrated;
    float force_n;             // NaN unless force calibration exists

    float speed_limit;
    float max_current_limit;
    MotionProfile profile;
};

class FingerController {
  public:
    FingerController();

    // Copies config, configures planner at the open angle and arms the finger
    // in the disabled (no PWM) state. The ServoManager must already have this
    // finger's output configured at index (config.id - 1).
    bool begin(const FingerConfig& config, ServoManager* servos);

    // --- Motion API --------------------------------------------------------
    OpResult setPosition(float angle_deg);
    OpResult jog(float delta_deg);
    OpResult open();
    OpResult close();
    void stop();

    OpResult enable();
    void disable();  // stop and hold last pulse (if attached)
    void relax();    // stop and detach pulse output; does not switch power

    OpResult setSpeed(float speed_deg_s);
    OpResult setSpeed(float speed_deg_s, float accel_deg_s2, float jerk_deg_s3);
    OpResult setProfile(MotionProfile profile);
    OpResult setGripProfile(GripProfile profile);

    // --- Periodic update ---------------------------------------------------
    // Reads no hardware directly: raw_adc comes from the HAL, and the new
    // reference is written to the PWM output. Returns true if the pulse was
    // written successfully (or output is detached/relaxed).
    bool update(float dt_s, uint16_t raw_adc, uint32_t now_ms);

    // --- Calibration -------------------------------------------------------
    OpResult calibrateOpenHere();
    OpResult calibrateClosedHere();
    OpResult setLimits(float min_deg, float max_deg);
    OpResult calibrateCurrentBaseline();
    OpResult setForceCalibration(float newton_per_amp, float offset_n);
    void clearForceCalibration();
    bool isCalibrated() const { return open_calibrated_ && closed_calibrated_; }

    // --- Fault handling ----------------------------------------------------
    OpResult resetFault();
    bool hasFault() const { return fault_; }

    // --- State queries -----------------------------------------------------
    uint8_t id() const { return cfg_.id; }
    const char* name() const { return cfg_.name; }
    const FingerConfig& config() const { return cfg_; }
    bool isEnabled() const { return enabled_; }
    bool isRelaxed() const { return relaxed_; }
    bool isMoving() const { return planner_.isMoving(); }
    float getPosition() const { return planner_.position(); }  // trajectory reference
    float getTarget() const { return planner_.target(); }
    float getCurrent() const { return current_.current(); }
    float getPeakCurrent() const { return current_.peakCurrent(); }
    float getBaselineCurrent() const { return current_.baselineCurrent(); }
    float getSpeedLimit() const { return speed_base_deg_s_ * gripSpeedScale(); }
    float getMaxCurrent() const { return current_.maxCurrent(); }
    MotionProfile getProfile() const { return planner_.profile(); }
    GripProfile getGripProfile() const { return grip_profile_; }
    const CurrentMonitor& currentMonitor() const { return current_; }
    const MotionPlanner& planner() const { return planner_; }
    FingerStatus getStatus() const;

  private:
    FingerConfig cfg_;
    MotionPlanner planner_;
    CurrentMonitor current_;
    ServoManager* servos_;
    uint8_t output_index_;

    bool enabled_;
    bool relaxed_;
    bool fault_;
    bool open_calibrated_;
    bool closed_calibrated_;

    float speed_base_deg_s_;
    float accel_base_deg_s2_;
    float jerk_base_deg_s3_;
    GripProfile grip_profile_;

    float gripSpeedScale() const;
    float gripCurrentScale() const;
    void applyEffectiveLimits();
    OpResult requireMovable() const;
    bool writeCurrentPulse();
};
