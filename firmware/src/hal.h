// Small hardware abstraction interfaces. The control core only depends on
// these, so it can run against ESP32-C6 hardware or mock objects in tests.
#pragma once

#include <stddef.h>
#include <stdint.h>

// One servo PWM output. Implementations may detach the pulse output; this
// firmware never switches servo power itself.
class IPwmOutput {
  public:
    virtual ~IPwmOutput() = default;
    virtual bool attach(uint8_t pin, uint32_t frequency_hz, uint8_t resolution_bits) = 0;
    virtual bool writePulseUs(uint32_t pulse_us) = 0;
    virtual void detach() = 0;
    virtual bool isAttached() const = 0;
};

// One ADC channel. raw is the uncalibrated converter count (0..4095).
class IAdcInput {
  public:
    virtual ~IAdcInput() = default;
    virtual void beginPin(uint8_t pin) = 0;
    virtual uint16_t readRaw(uint8_t pin) = 0;
};

// Line-oriented, non-blocking transport. readLine returns:
//   1  a complete line was stored in out (newline removed)
//   0  no complete line is ready
//  -1  the pending line exceeded maxLen and was discarded
class ITransport {
  public:
    virtual ~ITransport() = default;
    virtual int readLine(char* out, size_t maxLen) = 0;
    virtual void writeLine(const char* line) = 0;
};
