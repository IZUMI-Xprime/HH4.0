#include "Communication.h"

#include <ArduinoJson.h>
#include <cmath>
#include <cstring>

#include "hardware_config.h"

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

const char* humanMessage(ResultCode code) {
    switch (code) {
        case ResultCode::OK: return "ok";
        case ResultCode::INVALID_ARGUMENT: return "invalid argument";
        case ResultCode::OUT_OF_RANGE: return "value outside calibrated limits";
        case ResultCode::UNKNOWN_FINGER: return "finger must be 1..5";
        case ResultCode::DISABLED_STATE: return "finger is disabled or relaxed";
        case ResultCode::FAULT_ACTIVE: return "fault or emergency stop is active";
        case ResultCode::WRONG_MODE: return "command source is not active in this mode";
        case ResultCode::SOURCE_NOT_ALLOWED: return "source may not run this command";
        case ResultCode::NOT_CALIBRATED: return "calibration required";
        case ResultCode::LIMIT_VIOLATION: return "violates mechanical limits";
        case ResultCode::STORAGE_FULL: return "gesture storage is full";
        case ResultCode::NOT_FOUND: return "item not found";
        case ResultCode::NOT_READY: return "finger is not ready";
        case ResultCode::BUSY: return "finger is moving";
    }
    return "unknown error";
}

bool readNumber(JsonObjectConst obj, const char* key, float& out) {
    JsonVariantConst v = obj[key];
    if (!v.is<float>()) return false;
    const float value = v.as<float>();
    if (!std::isfinite(value)) return false;
    out = value;
    return true;
}

bool readInt(JsonObjectConst obj, const char* key, int& out) {
    JsonVariantConst v = obj[key];
    if (!v.is<int>()) return false;
    out = v.as<int>();
    return true;
}

bool readString(JsonObjectConst obj, const char* key, const char*& out) {
    JsonVariantConst v = obj[key];
    if (!v.is<const char*>()) return false;
    out = v.as<const char*>();
    return out != nullptr;
}

int fingerOrAll(JsonObjectConst obj) {
    int finger = 0;
    if (obj["finger"].isNull()) return 0;
    if (!readInt(obj, "finger", finger)) return -999;
    return finger;
}

void addFingerConfigJson(JsonObject f, const FingerConfig& c, bool available, bool calibrated) {
    f["id"] = c.id;
    f["name"] = c.name;
    f["available"] = available;
    f["calibrated"] = calibrated;
    f["servo_gpio"] = c.servo_gpio;
    f["current_gpio"] = c.current_adc_gpio;
    f["input_gpio"] = c.input_gpio;
    f["pwm_frequency_hz"] = c.pwm_frequency_hz;
    f["pwm_resolution_bits"] = c.pwm_resolution_bits;
    f["pulse_min_us"] = c.pwm_pulse_min_us;
    f["pulse_max_us"] = c.pwm_pulse_max_us;
    f["servo_inverted"] = c.servo_inverted;
    f["min_angle"] = c.min_angle_deg;
    f["max_angle"] = c.max_angle_deg;
    f["open_angle"] = c.open_angle_deg;
    f["closed_angle"] = c.closed_angle_deg;
    f["max_speed"] = c.max_speed_deg_s;
    f["max_accel"] = c.max_accel_deg_s2;
    f["max_jerk"] = c.max_jerk_deg_s3;
    f["shunt_ohms"] = c.shunt_ohms;
    f["adc_gain"] = c.voltage_gain;
    f["adc_offset_v"] = c.voltage_offset_v;
    f["contact_delta_a"] = c.contact_delta_a;
    f["warn_current_a"] = c.warn_current_a;
    f["max_current_a"] = c.max_current_a;
    f["force_calibrated"] = c.has_force_calibration;
}
}  // namespace

Communication::Communication(HandController& hand, ITransport& transport)
    : hand_(hand), transport_(transport), last_telemetry_ms_(0), telemetry_period_ms_(hw::kTelemetryPeriodMs) {}

void Communication::begin(uint32_t now_ms) {
    last_telemetry_ms_ = now_ms;
}

void Communication::tick(uint32_t now_ms) {
    // Bounded work per tick: at most four request lines, then events/telemetry.
    char line[kMaxLineLength];
    for (uint8_t i = 0; i < 4; ++i) {
        const int r = transport_.readLine(line, sizeof(line));
        if (r == 0) break;
        if (r < 0) {
            sendError(-1, false, "", "FRAME_TOO_LONG", "line exceeds 767 bytes");
            continue;
        }
        if (line[0] == '\0') continue;
        processLine(line, now_ms);
    }

    emitEvents(now_ms);
    if (static_cast<uint32_t>(now_ms - last_telemetry_ms_) >= telemetry_period_ms_) {
        last_telemetry_ms_ = now_ms;
        sendTelemetry(now_ms);
    }
}

void Communication::processLine(const char* line, uint32_t now_ms) {
    handleRequest(line, now_ms);
}

void Communication::sendDocument(void* json_document) {
    static char tx[8192];  // fixed static buffer, no heap allocation per frame
    JsonDocument& doc = *static_cast<JsonDocument*>(json_document);
    const size_t n = serializeJson(doc, tx, sizeof(tx));
    if (n == 0 || n >= sizeof(tx) - 1) {
        transport_.writeLine("{\"type\":\"error\",\"id\":null,\"ok\":false,\"code\":\"TX_OVERFLOW\",\"message\":\"response too large\"}");
        return;
    }
    tx[n] = '\0';
    transport_.writeLine(tx);
}

void Communication::sendOk(long id, bool has_id, const char* command, const char* message, float value,
                           bool has_value) {
    JsonDocument out;
    out["type"] = "ack";
    if (has_id) out["id"] = id;
    else out["id"] = nullptr;
    out["ok"] = true;
    out["command"] = command;
    out["message"] = message;
    if (has_value) out["value"] = value;
    sendDocument(&out);
}

void Communication::sendError(long id, bool has_id, const char* command, const char* code, const char* message) {
    JsonDocument out;
    out["type"] = "error";
    if (has_id) out["id"] = id;
    else out["id"] = nullptr;
    out["ok"] = false;
    out["command"] = command != nullptr ? command : "";
    out["code"] = code;
    out["message"] = message;
    sendDocument(&out);
}

void Communication::sendResult(long id, bool has_id, const char* command, const OpResult& result) {
    if (result.ok()) {
        sendOk(id, has_id, command, "ok", result.value, true);
    } else {
        sendError(id, has_id, command, toString(result.code), humanMessage(result.code));
    }
}

void Communication::sendPong(long id, bool has_id, uint32_t now_ms) {
    JsonDocument out;
    out["type"] = "pong";
    if (has_id) out["id"] = id;
    else out["id"] = nullptr;
    out["ok"] = true;
    out["firmware"] = HAND_FIRMWARE_VERSION;
    out["timestamp_ms"] = now_ms;
    sendDocument(&out);
}

void Communication::sendHello(long id, bool has_id) {
    JsonDocument out;
    out["type"] = "ack";
    if (has_id) out["id"] = id;
    else out["id"] = nullptr;
    out["ok"] = true;
    out["command"] = "HELLO";
    out["message"] = "ready";
    out["protocol"] = 1;
    out["firmware"] = HAND_FIRMWARE_VERSION;
    out["board"] = hw::kBoard;
    out["mcu"] = hw::kMcu;
    out["simulated"] = static_cast<bool>(HAND_SIMULATED);
    out["fingers"] = hw::kFingerCount;
    // 4096-byte JSON lines are accepted by the transport up to 767 bytes; the
    // capability list tells clients which optional commands exist.
    out["telemetry_period_ms"] = telemetry_period_ms_;
    sendDocument(&out);
}

void Communication::sendTelemetry(uint32_t now_ms) {
    JsonDocument out;
    out["type"] = "telemetry";
    out["protocol"] = 1;
    out["firmware"] = HAND_FIRMWARE_VERSION;
    out["board"] = hw::kBoard;
    out["mcu"] = hw::kMcu;
    out["simulated"] = static_cast<bool>(HAND_SIMULATED);
    out["timestamp_ms"] = now_ms;
    out["mode"] = toString(hand_.mode());
    out["estop"] = hand_.emergencyStopLatched();
    out["estop_reason"] = hand_.emergencyStopReason();
    out["camera_link_lost"] = hand_.cameraLinkLost();
    out["camera_loss_behavior"] = hand_.cameraLossBehavior() == CameraLossBehavior::STOP_MOTION ? "stop" : "hold";
    out["gesture_playing"] = hand_.gesturePlaying();
    out["active_gesture"] = hand_.activeGestureName();
    out["finger_select_mode"] = toString(hand_.fingerSelectMode());
    out["attached_fingers"] = hand_.availableCount();
    out["configured_fingers"] = hand_.configuredCount();
    out["position_feedback_available"] = false;  // open-loop hobby servos; no position encoder
    out["position_feedback_source"] = "none";

    JsonArray inputs = out["inputs"].to<JsonArray>();
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) inputs.add(hand_.auxInput(i));

    JsonArray fingers = out["fingers"].to<JsonArray>();
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
        JsonObject f = fingers.add<JsonObject>();
        if (!hand_.fingerAvailable(i)) {
            const FingerConfig* c = hand_.config(i);
            const bool cfg_ok = hand_.fingerConfigured(i);
            f["id"] = static_cast<uint8_t>(i + 1);
            f["name"] = c != nullptr && c->name != nullptr ? c->name : "Unavailable";
            f["configured"] = cfg_ok;
            f["attached"] = hand_.autoAttached(i);
            f["selected"] = hand_.manualSelected(i);
            f["available"] = false;
            f["enabled"] = false;
            f["relaxed"] = true;
            f["fault"] = !cfg_ok;
            f["fault_code"] = cfg_ok ? "NONE" : "NOT_READY";
            f["calibration_status"] = cfg_ok ? "detached" : "unavailable";
            f["calibrated"] = false;
            f["contact_detected"] = false;
            f["overcurrent_warning"] = false;
            f["limit_switch"] = hand_.auxInput(i);
            f["limit_triggered"] = false;
            f["limit_direction"] = 0;
            f["commanded_position"] = 0.0f;
            f["estimated_position"] = 0.0f;
            f["target_position"] = 0.0f;
            f["current"] = 0.0f;
            f["estimated_force_n"] = nullptr;
            if (c != nullptr) {
                f["servo_gpio"] = c->servo_gpio;
                f["current_gpio"] = c->current_adc_gpio;
                f["input_gpio"] = c->input_gpio;
            }
            continue;
        }
        const FingerStatus s = hand_.finger(i).getStatus();
        const FingerConfig* c = hand_.config(i);
        f["id"] = s.id;
        f["name"] = s.name;
        f["configured"] = true;
        f["attached"] = hand_.autoAttached(i);
        f["selected"] = hand_.manualSelected(i);
        f["available"] = true;
        f["enabled"] = s.enabled;
        f["relaxed"] = s.relaxed;
        f["fault"] = s.fault;
        f["fault_code"] = s.fault ? "OVERCURRENT" : "NONE";
        f["calibrated"] = s.calibrated;
        f["calibration_status"] = s.calibrated ? "calibrated" : "uncalibrated";
        f["open_calibrated"] = s.open_calibrated;
        f["closed_calibrated"] = s.closed_calibrated;
        f["baseline_calibrated"] = s.baseline_calibrated;
        f["contact_detected"] = s.contact;
        f["overcurrent_warning"] = s.warning;
        f["limit_switch"] = hand_.auxInput(i);
        f["limit_triggered"] = hand_.limitTriggered(i);
        f["limit_direction"] = hand_.limitHitDirection(i);
        f["moving"] = s.moving;

        // "commanded_position" is the live trajectory reference sent to PWM.
        // "target_position" is the requested goal. "estimated_position" is the
        // same open-loop trajectory reference, NOT measured physical feedback.
        f["commanded_position"] = s.commanded_position;
        f["estimated_position"] = s.commanded_position;
        f["target_position"] = s.target_position;
        f["position_feedback"] = "open_loop_trajectory";
        f["current"] = s.current;
        f["peak_current"] = s.peak_current;
        f["raw_adc"] = s.raw_adc;
        f["filtered_adc"] = s.filtered_adc;
        f["shunt_voltage"] = s.shunt_voltage;
        f["baseline_current"] = s.baseline_current;
        f["idle_current"] = s.idle_current;
        f["movement_current"] = s.movement_current;
        f["current_deviation"] = s.deviation;
        f["load_level"] = s.load_level;
        f["force_calibrated"] = s.force_calibrated;
        if (s.force_calibrated && std::isfinite(s.force_n)) f["estimated_force_n"] = s.force_n;
        else f["estimated_force_n"] = nullptr;
        f["speed_limit"] = s.speed_limit;
        f["max_current"] = s.max_current_limit;
        f["motion_profile"] = toString(s.profile);
        f["grip_profile"] = toString(s.grip_profile);
        if (c != nullptr) {
            f["servo_gpio"] = c->servo_gpio;
            f["current_gpio"] = c->current_adc_gpio;
            f["input_gpio"] = c->input_gpio;
            f["min_angle"] = c->min_angle_deg;
            f["max_angle"] = c->max_angle_deg;
            f["open_angle"] = c->open_angle_deg;
            f["closed_angle"] = c->closed_angle_deg;
        }
    }
    sendDocument(&out);
}

void Communication::emitEvents(uint32_t now_ms) {
    HandEvent event;
    for (uint8_t i = 0; i < 8; ++i) {
        if (!hand_.popEvent(event)) break;
        const char* name = "unknown";
        switch (event.type) {
            case HandEventType::FINGER_FAULT: name = "finger_fault"; break;
            case HandEventType::FINGER_WARNING: name = "finger_warning"; break;
            case HandEventType::CONTACT_ON: name = "contact_on"; break;
            case HandEventType::CONTACT_OFF: name = "contact_off"; break;
            case HandEventType::CAMERA_LINK_LOST: name = "camera_link_lost"; break;
            case HandEventType::CAMERA_LINK_RESTORED: name = "camera_link_restored"; break;
            case HandEventType::ESTOP: name = "estop"; break;
            case HandEventType::ESTOP_CLEARED: name = "estop_cleared"; break;
            case HandEventType::MODE_CHANGE: name = "mode_change"; break;
            case HandEventType::GESTURE_STARTED: name = "gesture_started"; break;
            case HandEventType::GESTURE_FINISHED: name = "gesture_finished"; break;
            case HandEventType::LIMIT_TRIGGERED: name = "limit_triggered"; break;
            case HandEventType::LIMIT_CLEARED: name = "limit_cleared"; break;
            case HandEventType::FINGER_PRESENCE: name = "finger_presence"; break;
        }
        JsonDocument out;
        out["type"] = "event";
        out["event"] = name;
        out["finger"] = event.finger;
        out["timestamp_ms"] = event.timestamp_ms;
        out["message"] = event.message;
        sendDocument(&out);
    }
    (void)now_ms;
}

void Communication::sendConfig(long id, bool has_id) {
    JsonDocument out;
    out["type"] = "config";
    if (has_id) out["id"] = id;
    else out["id"] = nullptr;
    out["firmware"] = HAND_FIRMWARE_VERSION;
    out["mcu"] = hw::kMcu;
    out["board"] = hw::kBoard;
    out["board_revision"] = hw::kBoardRevision;
    out["finger_count"] = hw::kFingerCount;
    out["finger_select_mode"] = toString(hand_.fingerSelectMode());
    out["attached_fingers"] = hand_.availableCount();
    out["simulated"] = static_cast<bool>(HAND_SIMULATED);

    JsonObject adc = out["adc"].to<JsonObject>();
    adc["resolution_bits"] = hw::kAdcResolutionBits;
    adc["max_count"] = hw::kAdcMaxCount;
    adc["attenuation_db"] = hw::kAdcAttenuationDb;
    adc["full_scale_volts"] = hw::kAdcFullScaleVolts;

    JsonObject wiring = out["wiring"].to<JsonObject>();
    wiring["led_gpio"] = hw::kLedGpio;
    wiring["i2c_available"] = hw::kI2cAvailable;
    wiring["shunt_bank_ohms"] = hw::kShuntBankOhms;
    wiring["cs_series_ohms"] = hw::kCsSeriesOhms;
    wiring["unresolved"] = "servo pulse limits, mechanical limits, open/closed angles, ADC full scale, current thresholds, force calibration";

    JsonArray servos = wiring["servo_gpio"].to<JsonArray>();
    JsonArray currents = wiring["current_gpio"].to<JsonArray>();
    JsonArray inputs = wiring["input_gpio"].to<JsonArray>();
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
        servos.add(hw::kServoGpio[i]);
        currents.add(hw::kCurrentSenseGpio[i]);
        inputs.add(hw::kInputGpio[i]);
    }

    JsonArray fingers = out["fingers"].to<JsonArray>();
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
        JsonObject f = fingers.add<JsonObject>();
        const FingerConfig* c = hand_.config(i);
        if (c == nullptr) continue;
        bool calibrated = hand_.fingerAvailable(i) && hand_.finger(i).isCalibrated();
        addFingerConfigJson(f, *c, hand_.fingerAvailable(i), calibrated);
    }
    sendDocument(&out);
}

void Communication::sendGestures(long id, bool has_id) {
    JsonDocument out;
    out["type"] = "gestures";
    if (has_id) out["id"] = id;
    else out["id"] = nullptr;
    out["active"] = hand_.activeGestureName();
    out["playing"] = hand_.gesturePlaying();
    JsonArray arr = out["gestures"].to<JsonArray>();
    const GestureLibrary& lib = hand_.gestures();
    for (uint8_t i = 0; i < lib.count(); ++i) {
        const Gesture* g = lib.at(i);
        JsonObject obj = arr.add<JsonObject>();
        obj["name"] = g->name;
        obj["builtin"] = g->builtin;
        obj["keyframes"] = g->keyframe_count;
        JsonArray fractions = obj["fractions"].to<JsonArray>();
        for (uint8_t f = 0; f < hw::kFingerCount; ++f) fractions.add(g->keyframes[0].fraction[f]);
    }
    sendDocument(&out);
}

void Communication::handleRequest(const char* line, uint32_t now_ms) {
    JsonDocument doc;
    const DeserializationError err = deserializeJson(doc, line);
    if (err) {
        sendError(-1, false, "", "INVALID_JSON", err.c_str());
        return;
    }
    if (!doc.is<JsonObject>()) {
        sendError(-1, false, "", "INVALID_JSON", "top-level value must be an object");
        return;
    }
    JsonObjectConst obj = doc.as<JsonObjectConst>();

    bool has_id = false;
    long id = -1;
    if (!obj["id"].isNull()) {
        if (!obj["id"].is<long>()) {
            sendError(-1, false, "", "INVALID_ARGUMENT", "id must be an integer");
            return;
        }
        id = obj["id"].as<long>();
        has_id = true;
    }

    const char* command = nullptr;
    if (!readString(obj, "command", command) || command[0] == '\0') {
        sendError(id, has_id, "", "INVALID_COMMAND", "command must be a non-empty string");
        return;
    }

    // Source is optional and defaults to manual. A malformed source is an error,
    // never a fallback that could bypass mode arbitration.
    CommandSource source = CommandSource::MANUAL;
    if (!obj["source"].isNull()) {
        const char* src_text = nullptr;
        if (!readString(obj, "source", src_text) || !parseCommandSource(src_text, source)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "unknown source");
            return;
        }
    }

    // --- Simple hand-wide commands ----------------------------------------
    if (std::strcmp(command, "PING") == 0) {
        sendPong(id, has_id, now_ms);
        return;
    }
    if (std::strcmp(command, "HELLO") == 0) {
        sendHello(id, has_id);
        return;
    }
    if (std::strcmp(command, "GET_STATUS") == 0 || std::strcmp(command, "GET_CURRENT") == 0) {
        if (std::strcmp(command, "GET_CURRENT") == 0) sendOk(id, has_id, command, "ok");
        else sendOk(id, has_id, command, "ok");
        sendTelemetry(now_ms);
        return;
    }
    if (std::strcmp(command, "GET_CONFIG") == 0) {
        sendConfig(id, has_id);
        return;
    }
    if (std::strcmp(command, "LIST_GESTURES") == 0) {
        sendGestures(id, has_id);
        return;
    }

    // --- Emergency stop: highest priority, accepted from every source ------
    if (std::strcmp(command, "EMERGENCY_STOP") == 0 || std::strcmp(command, "ESTOP") == 0) {
        const char* reason = "emergency stop";
        if (!obj["reason"].isNull()) {
            if (!readString(obj, "reason", reason)) {
                sendError(id, has_id, command, "INVALID_ARGUMENT", "reason must be a string");
                return;
            }
        }
        sendResult(id, has_id, command, hand_.emergencyStop(source, reason, now_ms));
        return;
    }
    if (std::strcmp(command, "CLEAR_ESTOP") == 0) {
        sendResult(id, has_id, command, hand_.clearEmergencyStop(source, now_ms));
        return;
    }

    // --- Mode --------------------------------------------------------------
    if (std::strcmp(command, "SET_MODE") == 0) {
        const char* mode_text = nullptr;
        OperatingMode mode;
        if (!readString(obj, "mode", mode_text) || !parseOperatingMode(mode_text, mode)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "mode is invalid");
            return;
        }
        sendResult(id, has_id, command, hand_.setMode(mode, source, now_ms));
        return;
    }
    if (std::strcmp(command, "SET_FINGER_MODE") == 0) {
        const char* mode_text = nullptr;
        FingerSelectMode fmode;
        if (!readString(obj, "mode", mode_text) || !parseFingerSelectMode(mode_text, fmode)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "mode must be auto or manual");
            return;
        }
        sendResult(id, has_id, command, hand_.setFingerSelectMode(fmode, source, now_ms));
        return;
    }
    if (std::strcmp(command, "SET_FINGER_SELECTION") == 0) {
        JsonArrayConst arr = obj["fingers"].as<JsonArrayConst>();
        if (arr.isNull() || arr.size() != hw::kFingerCount) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "fingers must be an array of 5 booleans");
            return;
        }
        bool selected[hw::kFingerCount]{};
        uint8_t i = 0;
        for (JsonVariantConst v : arr) {
            if (!v.is<bool>()) {
                sendError(id, has_id, command, "INVALID_ARGUMENT", "fingers must contain only booleans");
                return;
            }
            selected[i++] = v.as<bool>();
        }
        sendResult(id, has_id, command, hand_.setFingerSelection(selected, source, now_ms));
        return;
    }
    if (std::strcmp(command, "RESCAN_FINGERS") == 0) {
        sendResult(id, has_id, command, hand_.rescanFingers(source, now_ms));
        return;
    }
    if (std::strcmp(command, "SET_SAFE_BEHAVIOR") == 0) {
        const char* behavior = nullptr;
        if (!readString(obj, "behavior", behavior)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "behavior must be hold or stop");
            return;
        }
        CameraLossBehavior b;
        if (equalsIgnoreCase(behavior, "hold")) b = CameraLossBehavior::HOLD_LAST_POSITION;
        else if (equalsIgnoreCase(behavior, "stop")) b = CameraLossBehavior::STOP_MOTION;
        else {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "behavior must be hold or stop");
            return;
        }
        sendResult(id, has_id, command, hand_.setCameraLossBehavior(b, source));
        return;
    }

    // --- Motion commands ---------------------------------------------------
    if (std::strcmp(command, "SET_POSITION") == 0) {
        int finger = 0;
        float position = 0.0f;
        if (!readInt(obj, "finger", finger) || !readNumber(obj, "position", position)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger (int) and position (number) are required");
            return;
        }
        sendResult(id, has_id, command, hand_.setPosition(finger, position, source, now_ms));
        return;
    }
    if (std::strcmp(command, "SET_POSITIONS") == 0) {
        JsonArrayConst arr = obj["positions"].as<JsonArrayConst>();
        if (arr.isNull() || arr.size() != hw::kFingerCount) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "positions must be an array of 5 numbers");
            return;
        }
        float angles[hw::kFingerCount];
        uint8_t i = 0;
        for (JsonVariantConst v : arr) {
            if (!v.is<float>() || !std::isfinite(v.as<float>())) {
                sendError(id, has_id, command, "INVALID_ARGUMENT", "positions must contain only finite numbers");
                return;
            }
            angles[i++] = v.as<float>();
        }
        sendResult(id, has_id, command, hand_.setPositions(angles, source, now_ms));
        return;
    }
    if (std::strcmp(command, "JOG") == 0) {
        int finger = 0;
        float delta = 0.0f;
        if (!readInt(obj, "finger", finger) || !readNumber(obj, "delta", delta)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger (int) and delta (number) are required");
            return;
        }
        sendResult(id, has_id, command, hand_.jog(finger, delta, source, now_ms));
        return;
    }
    if (std::strcmp(command, "OPEN") == 0 || std::strcmp(command, "CLOSE") == 0) {
        const bool is_open = std::strcmp(command, "OPEN") == 0;
        const int finger = fingerOrAll(obj);
        if (finger == -999) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger must be an integer");
            return;
        }
        OpResult r;
        if (finger == 0) r = is_open ? hand_.openAll(source, now_ms) : hand_.closeAll(source, now_ms);
        else r = is_open ? hand_.openFinger(finger, source, now_ms) : hand_.closeFinger(finger, source, now_ms);
        sendResult(id, has_id, command, r);
        return;
    }
    if (std::strcmp(command, "LOAD_POSE") == 0) {
        const char* name = nullptr;
        if (!readString(obj, "name", name)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "name is required");
            return;
        }
        sendResult(id, has_id, command, hand_.loadPose(name, source, now_ms));
        return;
    }
    if (std::strcmp(command, "PLAY_GESTURE") == 0) {
        const char* name = nullptr;
        if (!readString(obj, "name", name)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "name is required");
            return;
        }
        sendResult(id, has_id, command, hand_.playGesture(name, source, now_ms));
        return;
    }

    // --- State and maintenance commands -----------------------------------
    if (std::strcmp(command, "STOP") == 0) {
        const int finger = fingerOrAll(obj);
        if (finger == -999) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger must be an integer");
            return;
        }
        sendResult(id, has_id, command, finger == 0 ? hand_.stopAll() : hand_.stopFinger(finger));
        return;
    }
    if (std::strcmp(command, "ENABLE") == 0) {
        const int finger = fingerOrAll(obj);
        if (finger == -999) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger must be an integer");
            return;
        }
        sendResult(id, has_id, command, finger == 0 ? hand_.enableAll(source) : hand_.enableFinger(finger, source));
        return;
    }
    if (std::strcmp(command, "DISABLE") == 0) {
        const int finger = fingerOrAll(obj);
        if (finger == -999) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger must be an integer");
            return;
        }
        if (finger == 0) sendResult(id, has_id, command, hand_.disableAll(source));
        else sendResult(id, has_id, command, hand_.disableFinger(finger, source));
        return;
    }
    if (std::strcmp(command, "RELAX") == 0) {
        const int finger = fingerOrAll(obj);
        if (finger == -999) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger must be an integer");
            return;
        }
        sendResult(id, has_id, command, finger == 0 ? hand_.relaxAll(source) : hand_.relaxFinger(finger, source));
        return;
    }
    if (std::strcmp(command, "RESET_FAULT") == 0) {
        const int finger = fingerOrAll(obj);
        if (finger == -999) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger must be an integer");
            return;
        }
        sendResult(id, has_id, command,
                   finger == 0 ? hand_.resetAllFaults(source) : hand_.resetFaultFinger(finger, source));
        return;
    }
    if (std::strcmp(command, "SET_SPEED") == 0) {
        int finger = 0;
        float speed = 0.0f;
        if (!readInt(obj, "finger", finger) || !readNumber(obj, "speed", speed)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger (int) and speed (number) are required");
            return;
        }
        bool has_accel = !obj["accel"].isNull();
        bool has_jerk = !obj["jerk"].isNull();
        float accel = 0.0f, jerk = 0.0f;
        if (has_accel && !readNumber(obj, "accel", accel)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "accel must be a number");
            return;
        }
        if (has_jerk && !readNumber(obj, "jerk", jerk)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "jerk must be a number");
            return;
        }
        sendResult(id, has_id, command,
                   hand_.setSpeed(finger, speed, accel, jerk, has_accel, has_jerk, source));
        return;
    }
    if (std::strcmp(command, "SET_PROFILE") == 0) {
        int finger = 0;
        const char* profile_text = nullptr;
        MotionProfile profile;
        if (!readInt(obj, "finger", finger) || !readString(obj, "profile", profile_text) ||
            !parseMotionProfile(profile_text, profile)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger and profile (linear|trapezoid|scurve) are required");
            return;
        }
        sendResult(id, has_id, command, hand_.setProfile(finger, profile, source));
        return;
    }
    if (std::strcmp(command, "SET_GRIP_PROFILE") == 0) {
        int finger = fingerOrAll(obj);
        if (finger == -999) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "finger must be an integer");
            return;
        }
        const char* profile_text = nullptr;
        GripProfile profile;
        if (!readString(obj, "profile", profile_text) || !parseGripProfile(profile_text, profile)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "profile must be gentle, normal or firm");
            return;
        }
        sendResult(id, has_id, command, hand_.setGripProfile(finger, profile, source));
        return;
    }

    // --- Calibration -------------------------------------------------------
    if (std::strcmp(command, "CALIBRATE") == 0) {
        const char* action = nullptr;
        int finger = 0;
        if (!readString(obj, "action", action) || !readInt(obj, "finger", finger)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "action (string) and finger (int) are required");
            return;
        }
        if (std::strcmp(action, "set_open") == 0) {
            sendResult(id, has_id, command, hand_.calibrateOpen(finger, source));
        } else if (std::strcmp(action, "set_closed") == 0) {
            sendResult(id, has_id, command, hand_.calibrateClosed(finger, source));
        } else if (std::strcmp(action, "set_limits") == 0) {
            float min_deg = 0.0f, max_deg = 0.0f;
            if (!readNumber(obj, "min", min_deg) || !readNumber(obj, "max", max_deg)) {
                sendError(id, has_id, command, "INVALID_ARGUMENT", "set_limits requires numeric min and max");
                return;
            }
            sendResult(id, has_id, command, hand_.calibrateLimits(finger, min_deg, max_deg, source));
        } else if (std::strcmp(action, "set_current_baseline") == 0) {
            sendResult(id, has_id, command, hand_.calibrateCurrentBaseline(finger, source));
        } else if (std::strcmp(action, "set_force_calibration") == 0) {
            float slope = 0.0f, offset = 0.0f;
            const char* slope_key = obj["n_per_a"].isNull() ? "slope" : "n_per_a";
            if (!readNumber(obj, slope_key, slope) || !readNumber(obj, "offset_n", offset)) {
                sendError(id, has_id, command, "INVALID_ARGUMENT", "set_force_calibration requires n_per_a and offset_n");
                return;
            }
            sendResult(id, has_id, command, hand_.setForceCalibration(finger, slope, offset, source));
        } else if (std::strcmp(action, "clear_force_calibration") == 0) {
            sendResult(id, has_id, command, hand_.clearForceCalibration(finger, source));
        } else {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "unknown calibration action");
        }
        return;
    }

    // --- Pose storage ------------------------------------------------------
    if (std::strcmp(command, "SAVE_POSE") == 0) {
        const char* name = nullptr;
        if (!readString(obj, "name", name)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "name is required");
            return;
        }
        sendResult(id, has_id, command, hand_.savePose(name, source));
        return;
    }
    if (std::strcmp(command, "DELETE_POSE") == 0) {
        const char* name = nullptr;
        if (!readString(obj, "name", name)) {
            sendError(id, has_id, command, "INVALID_ARGUMENT", "name is required");
            return;
        }
        sendResult(id, has_id, command, hand_.deletePose(name, source));
        return;
    }

    sendError(id, has_id, command, "UNKNOWN_COMMAND", "command is not supported");
}
