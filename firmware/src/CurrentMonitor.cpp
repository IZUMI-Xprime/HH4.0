#include "CurrentMonitor.h"

#include <cmath>

#include "hardware_config.h"

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

CurrentMonitor::CurrentMonitor()
    : limit_scale_(1.0f),
      median_pos_(0),
      median_count_(0),
      avg_pos_(0),
      avg_count_(0),
      ema_initialized_(false),
      raw_adc_(0),
      filtered_raw_(0.0f),
      filtered_adc_(0.0f),
      shunt_voltage_(0.0f),
      current_a_(0.0f),
      peak_a_(0.0f),
      baseline_a_(0.0f),
      idle_a_(0.0f),
      load_level_(0.0f),
      movement_a_(0.0f),
      deviation_a_(0.0f),
      baseline_calibrated_(false),
      contact_timer_ms_(0.0f),
      release_timer_ms_(0.0f),
      warn_timer_ms_(0.0f),
      overload_timer_ms_(0.0f),
      contact_(false),
      warning_(false),
      fault_(false),
      warn_threshold_a_(0.0f),
      max_threshold_a_(0.0f),
      force_calibrated_(false) {
    for (uint8_t i = 0; i < 7; ++i) median_buf_[i] = 0;
    for (uint8_t i = 0; i < 16; ++i) avg_buf_[i] = 0;
}

void CurrentMonitor::configure(const FingerConfig& config) {
    cfg_ = config;
    limit_scale_ = 1.0f;
    median_pos_ = 0;
    median_count_ = 0;
    avg_pos_ = 0;
    avg_count_ = 0;
    ema_initialized_ = false;
    raw_adc_ = 0;
    filtered_raw_ = 0.0f;
    filtered_adc_ = 0.0f;
    shunt_voltage_ = 0.0f;
    current_a_ = 0.0f;
    peak_a_ = 0.0f;
    baseline_a_ = cfg_.idle_baseline_current_a;
    idle_a_ = baseline_a_;
    load_level_ = 0.0f;
    movement_a_ = baseline_a_;
    deviation_a_ = 0.0f;
    baseline_calibrated_ = false;
    contact_timer_ms_ = 0.0f;
    release_timer_ms_ = 0.0f;
    warn_timer_ms_ = 0.0f;
    overload_timer_ms_ = 0.0f;
    contact_ = false;
    warning_ = false;
    fault_ = false;
    force_calibrated_ = cfg_.has_force_calibration;
    applyThresholds();
}

void CurrentMonitor::applyThresholds() {
    warn_threshold_a_ = cfg_.warn_current_a * limit_scale_;
    max_threshold_a_ = cfg_.max_current_a * limit_scale_;
    // Even a malformed scaled pair must never invert the thresholds.
    if (warn_threshold_a_ >= max_threshold_a_) warn_threshold_a_ = max_threshold_a_ * 0.9f;
}

void CurrentMonitor::setCurrentLimitScale(float scale) {
    if (!std::isfinite(scale)) return;
    limit_scale_ = clampf(scale, 0.2f, 1.0f);
    applyThresholds();
}

void CurrentMonitor::setForceCalibration(float newton_per_amp, float offset_n) {
    if (!std::isfinite(newton_per_amp) || !std::isfinite(offset_n) || newton_per_amp <= 0.0f) return;
    cfg_.force_n_per_a = newton_per_amp;
    cfg_.force_offset_n = offset_n;
    force_calibrated_ = true;
}

void CurrentMonitor::clearForceCalibration() {
    force_calibrated_ = false;
}

float CurrentMonitor::estimatedForceN() const {
    if (!force_calibrated_) return NAN;
    const float f = cfg_.force_n_per_a * current_a_ + cfg_.force_offset_n;
    return f > 0.0f ? f : 0.0f;
}

float CurrentMonitor::rawToVoltage(uint16_t raw_adc) const {
    if (raw_adc > 4095) raw_adc = 4095;
    // Nominal ESP32-C6 6 dB full scale from hardware_config.h. Per-channel
    // gain/offset below absorb ADC and board tolerances once measured.
    float pin_voltage = static_cast<float>(raw_adc) / 4095.0f * hw::kAdcFullScaleVolts;
    float shunt_voltage = pin_voltage * cfg_.voltage_gain + cfg_.voltage_offset_v;
    if (shunt_voltage < 0.0f) shunt_voltage = 0.0f;
    return shunt_voltage;
}

float CurrentMonitor::rawToCurrent(uint16_t raw_adc) const {
    const float v = rawToVoltage(raw_adc);
    return v / cfg_.shunt_ohms;
}

float CurrentMonitor::medianFiltered(uint16_t newest) {
    const uint8_t window = cfg_.median_window;
    median_buf_[median_pos_] = newest;
    median_pos_ = static_cast<uint8_t>((median_pos_ + 1) % window);
    if (median_count_ < window) ++median_count_;

    uint16_t sorted[7];
    for (uint8_t i = 0; i < median_count_; ++i) sorted[i] = median_buf_[i];
    for (uint8_t i = 1; i < median_count_; ++i) {
        uint16_t key = sorted[i];
        int j = static_cast<int>(i) - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            --j;
        }
        sorted[j + 1] = key;
    }
    return static_cast<float>(sorted[median_count_ / 2]);
}

float CurrentMonitor::movingAverage(uint16_t sample) {
    const uint8_t window = cfg_.moving_average_window;
    avg_buf_[avg_pos_] = sample;
    avg_pos_ = static_cast<uint8_t>((avg_pos_ + 1) % window);
    if (avg_count_ < window) ++avg_count_;
    uint32_t sum = 0;
    for (uint8_t i = 0; i < avg_count_; ++i) sum += avg_buf_[i];
    return static_cast<float>(sum) / static_cast<float>(avg_count_);
}

void CurrentMonitor::update(uint16_t raw_adc, float dt_s, bool moving, uint32_t /*now_ms*/) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) return;
    if (dt_s > 0.1f) dt_s = 0.1f;
    const float dt_ms = dt_s * 1000.0f;
    if (raw_adc > 4095) raw_adc = 4095;
    raw_adc_ = raw_adc;

    // 1) Median spike rejection, 2) moving average, 3) EMA. All windows are
    // bounded and live in fixed-size arrays.
    const float med = medianFiltered(raw_adc);
    const float avg = movingAverage(static_cast<uint16_t>(med + 0.5f));
    if (!ema_initialized_) {
        filtered_raw_ = avg;
        ema_initialized_ = true;
    } else {
        filtered_raw_ = cfg_.filter_alpha * avg + (1.0f - cfg_.filter_alpha) * filtered_raw_;
    }

    filtered_adc_ = filtered_raw_;
    const float clamped_raw = clampf(filtered_raw_, 0.0f, 4095.0f);
    shunt_voltage_ = rawToVoltage(static_cast<uint16_t>(clamped_raw + 0.5f));
    current_a_ = shunt_voltage_ / cfg_.shunt_ohms;
    if (current_a_ > peak_a_) peak_a_ = current_a_;

    // Startup baseline capture: while the finger is idle at boot, let the
    // baseline converge to the real idle current. This avoids false contact
    // events when the compiled placeholder baseline is far from the hardware.
    if (!baseline_calibrated_ && !moving && !fault_) {
        baseline_a_ = 0.15f * current_a_ + 0.85f * baseline_a_;
    }

    deviation_a_ = current_a_ - baseline_a_;

    // Contact detection with hold time and hysteresis.
    const float delta = cfg_.contact_delta_a;
    const float release_threshold = delta * (1.0f - cfg_.contact_hysteresis);
    if (!contact_) {
        release_timer_ms_ = 0.0f;
        if (deviation_a_ > delta) {
            contact_timer_ms_ += dt_ms;
            if (contact_timer_ms_ >= static_cast<float>(cfg_.contact_hold_ms)) {
                contact_ = true;
                contact_timer_ms_ = 0.0f;
            }
        } else {
            contact_timer_ms_ = 0.0f;
        }
    } else {
        contact_timer_ms_ = 0.0f;
        if (deviation_a_ < release_threshold) {
            release_timer_ms_ += dt_ms;
            if (release_timer_ms_ >= static_cast<float>(cfg_.contact_hold_ms)) {
                contact_ = false;
                release_timer_ms_ = 0.0f;
            }
        } else {
            release_timer_ms_ = 0.0f;
        }
    }

    // Overcurrent warning with a short debounce and small release hysteresis.
    const float warn_release = warn_threshold_a_ * 0.92f;
    if (!warning_) {
        if (current_a_ > warn_threshold_a_) {
            warn_timer_ms_ += dt_ms;
            if (warn_timer_ms_ >= static_cast<float>(cfg_.overload_duration_ms) * 0.5f) {
                warning_ = true;
                warn_timer_ms_ = 0.0f;
            }
        } else {
            warn_timer_ms_ = 0.0f;
        }
    } else if (current_a_ < warn_release) {
        warning_ = false;
    }

    // Severe overcurrent: sustained above the effective maximum latches a
    // fault. The finger controller stops motion but keeps the output attached.
    if (!fault_) {
        if (current_a_ > max_threshold_a_) {
            overload_timer_ms_ += dt_ms;
            if (overload_timer_ms_ >= static_cast<float>(cfg_.overload_duration_ms)) {
                fault_ = true;
                overload_timer_ms_ = 0.0f;
            }
        } else {
            overload_timer_ms_ = 0.0f;
        }
    }

    // Adaptive idle / movement baselines. Baseline only adapts while idle and
    // not in contact, so a sustained loaded condition is not learned away.
    if (!moving && !contact_ && !fault_) {
        const float a = 0.02f;
        idle_a_ = a * current_a_ + (1.0f - a) * idle_a_;
        if (std::fabs(deviation_a_) < cfg_.contact_delta_a * 0.25f) {
            const float b = 0.002f;
            baseline_a_ = b * current_a_ + (1.0f - b) * baseline_a_;
            deviation_a_ = current_a_ - baseline_a_;
        }
    } else if (moving && !contact_ && !fault_) {
        const float a = 0.05f;
        movement_a_ = a * current_a_ + (1.0f - a) * movement_a_;
    }

    const float span = max_threshold_a_ - baseline_a_;
    load_level_ = span > 1.0e-4f ? clampf((current_a_ - baseline_a_) / span, 0.0f, 1.0f) : 0.0f;
}

void CurrentMonitor::resetBaselineToCurrent() {
    baseline_a_ = current_a_;
    idle_a_ = current_a_;
    movement_a_ = current_a_;
    deviation_a_ = 0.0f;
    baseline_calibrated_ = true;
    contact_ = false;
    contact_timer_ms_ = 0.0f;
    release_timer_ms_ = 0.0f;
    peak_a_ = current_a_;
}

bool CurrentMonitor::resetFault() {
    if (!fault_) return true;
    // Refuse a reset while the overload is still present.
    if (current_a_ > warn_threshold_a_) return false;
    fault_ = false;
    overload_timer_ms_ = 0.0f;
    contact_ = false;
    contact_timer_ms_ = 0.0f;
    release_timer_ms_ = 0.0f;
    return true;
}
