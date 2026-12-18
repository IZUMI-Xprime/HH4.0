#include "types.h"

#include <cstring>

const char* toString(MotionProfile p) {
    switch (p) {
        case MotionProfile::LINEAR: return "linear";
        case MotionProfile::TRAPEZOID: return "trapezoid";
        case MotionProfile::SCURVE: return "scurve";
    }
    return "unknown";
}

const char* toString(OperatingMode m) {
    switch (m) {
        case OperatingMode::MANUAL: return "MANUAL";
        case OperatingMode::CAMERA: return "CAMERA";
        case OperatingMode::GESTURE: return "GESTURE";
        case OperatingMode::DIGITAL_TWIN: return "DIGITAL_TWIN";
        case OperatingMode::CALIBRATION: return "CALIBRATION";
        case OperatingMode::SAFE: return "SAFE";
    }
    return "UNKNOWN";
}

const char* toString(CommandSource s) {
    switch (s) {
        case CommandSource::MANUAL: return "manual";
        case CommandSource::CAMERA: return "camera";
        case CommandSource::GESTURE: return "gesture";
        case CommandSource::DIGITAL_TWIN: return "twin";
        case CommandSource::CALIBRATION: return "calibration";
        case CommandSource::SYSTEM: return "system";
    }
    return "unknown";
}

const char* toString(GripProfile g) {
    switch (g) {
        case GripProfile::GENTLE: return "gentle";
        case GripProfile::NORMAL: return "normal";
        case GripProfile::FIRM: return "firm";
    }
    return "unknown";
}

const char* toString(FingerSelectMode m) {
    switch (m) {
        case FingerSelectMode::AUTO: return "auto";
        case FingerSelectMode::MANUAL: return "manual";
    }
    return "unknown";
}

const char* toString(ResultCode c) {
    switch (c) {
        case ResultCode::OK: return "OK";
        case ResultCode::INVALID_ARGUMENT: return "INVALID_ARGUMENT";
        case ResultCode::OUT_OF_RANGE: return "OUT_OF_RANGE";
        case ResultCode::UNKNOWN_FINGER: return "UNKNOWN_FINGER";
        case ResultCode::DISABLED_STATE: return "DISABLED";
        case ResultCode::FAULT_ACTIVE: return "FAULT_ACTIVE";
        case ResultCode::WRONG_MODE: return "WRONG_MODE";
        case ResultCode::SOURCE_NOT_ALLOWED: return "SOURCE_NOT_ALLOWED";
        case ResultCode::NOT_CALIBRATED: return "NOT_CALIBRATED";
        case ResultCode::LIMIT_VIOLATION: return "LIMIT_VIOLATION";
        case ResultCode::STORAGE_FULL: return "STORAGE_FULL";
        case ResultCode::NOT_FOUND: return "NOT_FOUND";
        case ResultCode::NOT_READY: return "NOT_READY";
        case ResultCode::BUSY: return "BUSY";
    }
    return "UNKNOWN";
}

namespace {
bool equalsIgnoreCase(const char* a, const char* b) {
    if (a == nullptr || b == nullptr) return false;
    while (*a && *b) {
        char ca = *a++;
        char cb = *b++;
        if (ca >= 'A' && ca <= 'Z') ca = static_cast<char>(ca - 'A' + 'a');
        if (cb >= 'A' && cb <= 'Z') cb = static_cast<char>(cb - 'A' + 'a');
        if (ca != cb) return false;
    }
    return *a == '\0' && *b == '\0';
}
}  // namespace

bool parseMotionProfile(const char* text, MotionProfile& out) {
    if (equalsIgnoreCase(text, "linear")) { out = MotionProfile::LINEAR; return true; }
    if (equalsIgnoreCase(text, "trapezoid") || equalsIgnoreCase(text, "trapezoidal")) {
        out = MotionProfile::TRAPEZOID; return true;
    }
    if (equalsIgnoreCase(text, "scurve") || equalsIgnoreCase(text, "s_curve") || equalsIgnoreCase(text, "s-curve")) {
        out = MotionProfile::SCURVE; return true;
    }
    return false;
}

bool parseOperatingMode(const char* text, OperatingMode& out) {
    if (equalsIgnoreCase(text, "MANUAL")) { out = OperatingMode::MANUAL; return true; }
    if (equalsIgnoreCase(text, "CAMERA") || equalsIgnoreCase(text, "CAMERA_TRACKING")) { out = OperatingMode::CAMERA; return true; }
    if (equalsIgnoreCase(text, "GESTURE") || equalsIgnoreCase(text, "PREDEFINED_GESTURES")) { out = OperatingMode::GESTURE; return true; }
    if (equalsIgnoreCase(text, "DIGITAL_TWIN") || equalsIgnoreCase(text, "TWIN")) { out = OperatingMode::DIGITAL_TWIN; return true; }
    if (equalsIgnoreCase(text, "CALIBRATION")) { out = OperatingMode::CALIBRATION; return true; }
    if (equalsIgnoreCase(text, "SAFE") || equalsIgnoreCase(text, "SAFE_MODE")) { out = OperatingMode::SAFE; return true; }
    return false;
}

bool parseCommandSource(const char* text, CommandSource& out) {
    if (equalsIgnoreCase(text, "manual")) { out = CommandSource::MANUAL; return true; }
    if (equalsIgnoreCase(text, "camera")) { out = CommandSource::CAMERA; return true; }
    if (equalsIgnoreCase(text, "gesture")) { out = CommandSource::GESTURE; return true; }
    if (equalsIgnoreCase(text, "twin") || equalsIgnoreCase(text, "digital_twin")) { out = CommandSource::DIGITAL_TWIN; return true; }
    if (equalsIgnoreCase(text, "calibration")) { out = CommandSource::CALIBRATION; return true; }
    if (equalsIgnoreCase(text, "system")) { out = CommandSource::SYSTEM; return true; }
    return false;
}

bool parseGripProfile(const char* text, GripProfile& out) {
    if (equalsIgnoreCase(text, "gentle")) { out = GripProfile::GENTLE; return true; }
    if (equalsIgnoreCase(text, "normal")) { out = GripProfile::NORMAL; return true; }
    if (equalsIgnoreCase(text, "firm")) { out = GripProfile::FIRM; return true; }
    return false;
}

bool parseFingerSelectMode(const char* text, FingerSelectMode& out) {
    if (equalsIgnoreCase(text, "auto")) { out = FingerSelectMode::AUTO; return true; }
    if (equalsIgnoreCase(text, "manual")) { out = FingerSelectMode::MANUAL; return true; }
    return false;
}
