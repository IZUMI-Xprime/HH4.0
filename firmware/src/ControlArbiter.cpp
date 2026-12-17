#include "ControlArbiter.h"

ControlArbiter::ControlArbiter() : mode_(OperatingMode::SAFE) {}

void ControlArbiter::begin(OperatingMode mode) { mode_ = mode; }

bool ControlArbiter::canSwitchMode(CommandSource source) const {
    return source == CommandSource::MANUAL || source == CommandSource::SYSTEM;
}

bool ControlArbiter::allows(CommandSource source, CommandClass command) const {
    // A system source is the firmware/host maintenance path. It may not drive
    // motion while in SAFE or DIGITAL_TWIN modes; those checks follow.
    switch (command) {
        case CommandClass::MAINTENANCE:
            return source == CommandSource::MANUAL || source == CommandSource::SYSTEM;

        case CommandClass::ENABLE:
            if (source != CommandSource::MANUAL && source != CommandSource::SYSTEM) return false;
            return mode_ != OperatingMode::SAFE;

        case CommandClass::CALIBRATION:
            if (mode_ != OperatingMode::CALIBRATION) return false;
            return source == CommandSource::CALIBRATION || source == CommandSource::MANUAL ||
                   source == CommandSource::SYSTEM;

        case CommandClass::PLAYBACK_TRIGGER:
            if (mode_ != OperatingMode::GESTURE) return false;
            return source == CommandSource::GESTURE || source == CommandSource::MANUAL ||
                   source == CommandSource::SYSTEM;

        case CommandClass::MOTION:
            if (source == CommandSource::SYSTEM) {
                return mode_ != OperatingMode::SAFE && mode_ != OperatingMode::DIGITAL_TWIN;
            }
            switch (mode_) {
                case OperatingMode::MANUAL:
                    return source == CommandSource::MANUAL;
                case OperatingMode::CAMERA:
                    return source == CommandSource::CAMERA;
                case OperatingMode::GESTURE:
                    return source == CommandSource::GESTURE;
                case OperatingMode::CALIBRATION:
                    return source == CommandSource::CALIBRATION || source == CommandSource::MANUAL;
                case OperatingMode::DIGITAL_TWIN:
                case OperatingMode::SAFE:
                    return false;
            }
            return false;
    }
    return false;
}
