// Per-finger current measurement, filtering, contact estimation and protection.
//
// IMPORTANT: this class estimates current from the low-side shunt voltage. It
// does NOT measure true fingertip force. Force output is only valid after an
// explicit external force-sensor calibration has been supplied.
#pragma once

#include <stdint.h>

#include "finger_types.h"

class CurrentMonitor {
  public:
    CurrentMonitor();

    void configure(const FingerConfig& config);

    // Feed one raw ADC sample. dt_s is the control period in seconds.
    void update(uint16_t raw_adc, float dt_s, bool moving, uint32_t now_ms);

    // Converts one raw count to shunt voltage (V) and servo current (A).
    // Vin = raw / ADC_MAX * ADC_FULL_SCALE
    // Vshunt = Vin * voltage_gain + voltage_offset
    // Current = max(0, Vshunt / shunt_ohms)
    float rawToVoltage(uint16_t raw_adc) const;
    float rawToCurrent(uint16_t raw_adc) const;

    // Baseline management (idle, no load). resetBaselineToCurrent captures the
    // present filtered current; adaptive idle tracking runs slowly afterwards.
    void resetBaselineToCurrent();
    bool baselineCalibrated() const { return baseline_calibrated_; }

    // Severe fault is latched. Reset is refused while current is still high.
    bool resetFault();

    // Grip profile scaling. Current scale in (0.2, 1.0]; warning and maximum
    // thresholds are scaled, but never above the configured hardware limits.
    void setCurrentLimitScale(float scale);
    float currentLimitScale() const { return limit_scale_; }

    // External force calibration: force_N = slope * current_A + offset_N.
    // Until setForceCalibration() is called, forceCalibrated() is false and
    // telemetry must label the output as estimated contact/load level only.
    void setForceCalibration(float newton_per_amp, float offset_n);
    void clearForceCalibration();
    bool forceCalibrated() const { return force_calibrated_; }
    float estimatedForceN() const;

    // Raw and filtered values
    uint16_t rawAdc() const { return raw_adc_; }
    float filteredAdc() const { return filtered_adc_; }
    float shuntVoltage() const { return shunt_voltage_; }
    float current() const { return current_a_; }
    float baselineCurrent() const { return baseline_a_; }
    float idleCurrent() const { return idle_a_; }
    float movementCurrent() const { return movement_a_; }
    float deviation() const { return deviation_a_; }
    float peakCurrent() const { return peak_a_; }
    float loadLevel() const { return load_level_; }  // 0..1, not a force in newtons

    float warnCurrent() const { return warn_threshold_a_; }
    float maxCurrent() const { return max_threshold_a_; }

    bool contactDetected() const { return contact_; }
    bool overcurrentWarning() const { return warning_; }
    bool overcurrentFault() const { return fault_; }

  private:
    FingerConfig cfg_;
    float limit_scale_;

    // Median filter ring
    uint16_t median_buf_[7];
    uint8_t median_pos_;
    uint8_t median_count_;
    // Moving average ring
    uint16_t avg_buf_[16];
    uint8_t avg_pos_;
    uint8_t avg_count_;

    bool ema_initialized_;
    uint16_t raw_adc_;
    float filtered_raw_;
    float filtered_adc_;
    float shunt_voltage_;
    float current_a_;
    float peak_a_;

    float baseline_a_;
    float idle_a_;
    float load_level_;
    float movement_a_;
    float deviation_a_;
    bool baseline_calibrated_;
    float contact_timer_ms_;
    float release_timer_ms_;
    float warn_timer_ms_;
    float overload_timer_ms_;
    bool contact_;
    bool warning_;
    bool fault_;

    float warn_threshold_a_;
    float max_threshold_a_;
    bool force_calibrated_;

    float medianFiltered(uint16_t newest);
    float movingAverage(uint16_t sample);
    void applyThresholds();
};
