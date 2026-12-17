// Maps calibrated servo angles to LEDC pulse widths and owns the five PWM
// output objects. Pulse limits, frequency, resolution and direction are read
// from each finger's config, never assumed globally.
#pragma once

#include <stdint.h>

#include "finger_types.h"
#include "hal.h"

class ServoManager {
  public:
    static constexpr uint8_t kMaxOutputs = 5;

    ServoManager();

    void configure(uint8_t index, const FingerConfig* config, IPwmOutput* output);
    bool isValid(uint8_t index) const;

    // Attaches the output if needed and writes the pulse for angle_deg.
    bool writeAngle(uint8_t index, float angle_deg);

    // Removes the pulse output. This does not switch servo power.
    void detach(uint8_t index);

    // Converts a servo angle to a pulse width using this finger's mapping.
    // Values outside the finger's PWM angle span are clamped to pulse limits.
    static uint32_t angleToPulseUs(const FingerConfig& config, float angle_deg);

    // Converts a pulse width to a duty count for the given timer settings.
    static uint32_t pulseToDuty(uint32_t pulse_us, uint32_t frequency_hz, uint8_t resolution_bits);

  private:
    const FingerConfig* configs_[kMaxOutputs];
    IPwmOutput* outputs_[kMaxOutputs];
    bool attached_[kMaxOutputs];
};
