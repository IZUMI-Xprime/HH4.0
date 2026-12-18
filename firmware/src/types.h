// Shared enums and small result types for the portable hand core.
#pragma once

#include <stdint.h>

enum class MotionProfile : uint8_t {
    LINEAR = 0,     // Constant speed, immediate start/stop (no accel ramp).
    TRAPEZOID = 1,  // Accel-limited ramp, cruise, decel to target.
    SCURVE = 2,     // Jerk-limited version of the trapezoid.
};

enum class OperatingMode : uint8_t {
    MANUAL = 0,
    CAMERA = 1,
    GESTURE = 2,
    DIGITAL_TWIN = 3,
    CALIBRATION = 4,
    SAFE = 5,
};

// Where a command came from. The arbiter uses this to prevent one interface
// from driving the hand while another mode owns it.
enum class CommandSource : uint8_t {
    MANUAL = 0,
    CAMERA = 1,
    GESTURE = 2,
    DIGITAL_TWIN = 3,
    CALIBRATION = 4,
    SYSTEM = 5,
};

enum class GripProfile : uint8_t {
    GENTLE = 0,
    NORMAL = 1,
    FIRM = 2,
};

enum class FingerSelectMode : uint8_t {
    AUTO = 0,
    MANUAL = 1,
};

enum class ResultCode : uint8_t {
    OK = 0,
    INVALID_ARGUMENT,
    OUT_OF_RANGE,
    UNKNOWN_FINGER,
    DISABLED_STATE,  // named to avoid Arduino's DISABLED GPIO macro
    FAULT_ACTIVE,
    WRONG_MODE,
    SOURCE_NOT_ALLOWED,
    NOT_CALIBRATED,
    LIMIT_VIOLATION,
    STORAGE_FULL,
    NOT_FOUND,
    NOT_READY,
    BUSY,
};

struct OpResult {
    ResultCode code = ResultCode::OK;
    float value = 0.0f;  // optional numeric payload (e.g. clamped jog result)

    bool ok() const { return code == ResultCode::OK; }
    static OpResult success(float v = 0.0f) { return OpResult{ResultCode::OK, v}; }
    static OpResult failure(ResultCode c) { return OpResult{c, 0.0f}; }
};

const char* toString(MotionProfile p);
const char* toString(OperatingMode m);
const char* toString(CommandSource s);
const char* toString(GripProfile g);
const char* toString(FingerSelectMode m);
const char* toString(ResultCode c);

bool parseMotionProfile(const char* text, MotionProfile& out);
bool parseOperatingMode(const char* text, OperatingMode& out);
bool parseCommandSource(const char* text, CommandSource& out);
bool parseGripProfile(const char* text, GripProfile& out);
bool parseFingerSelectMode(const char* text, FingerSelectMode& out);
