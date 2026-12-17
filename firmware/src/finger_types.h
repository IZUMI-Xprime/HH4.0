// Per-finger description. All values are data, so a finger can be changed,
// calibrated or removed without touching the control code.
#pragma once

#include <stdint.h>

#include "types.h"

struct FingerConfig {
    // Identity and wiring
    uint8_t id;                 // 1..5, matches Servo_n / CS_n / I_n
    const char* name;           // human-readable name
    uint8_t servo_gpio;
    uint8_t current_adc_gpio;
    uint8_t input_gpio;

    // Servo PWM configuration
    uint32_t pwm_frequency_hz;
    uint8_t pwm_resolution_bits;
    uint32_t pwm_pulse_min_us;
    uint32_t pwm_pulse_max_us;
    float pwm_angle_min_deg;    // angle that produces pulse_min_us
    float pwm_angle_max_deg;    // angle that produces pulse_max_us
    bool servo_inverted;        // true reverses the pulse-to-angle direction

    // Mechanical command domain (calibrated servo angles, degrees)
    float min_angle_deg;
    float max_angle_deg;
    float open_angle_deg;
    float closed_angle_deg;

    // Motion limits and defaults
    float max_speed_deg_s;
    float max_accel_deg_s2;
    float max_jerk_deg_s3;
    float default_speed_deg_s;
    float default_accel_deg_s2;
    float default_jerk_deg_s3;
    MotionProfile default_profile;

    // Current channel conversion and filtering
    float shunt_ohms;
    float voltage_gain;          // V/V, 1.0 with no amplifier
    float voltage_offset_v;      // measured voltage at zero current
    float idle_baseline_current_a;  // initial estimate; adapts at idle
    float filter_alpha;          // EMA weight for the newest sample (0..1)
    uint8_t median_window;       // 1,3,5 or 7
    uint8_t moving_average_window;  // 1..16
    float contact_delta_a;       // rise above baseline that starts contact detection
    float contact_hysteresis;    // fraction of delta released before contact clears
    uint32_t contact_hold_ms;    // rise must persist this long to count as contact

    // Protection (these are conservative placeholders until measured)
    float warn_current_a;
    float max_current_a;         // severe limit; latched fault above this
    uint32_t overload_duration_ms;

    // Force calibration interface. Leave has_force_calibration false until a
    // reference force sensor has been used to fit force_n = slope * current_a + offset_n.
    bool has_force_calibration;
    float force_n_per_a;
    float force_offset_n;
};
