// Newline-delimited JSON protocol endpoint. Non-blocking: tick() reads only
// complete lines, emits queued events and sends periodic telemetry.
//
// See shared/protocol.md for the complete command and telemetry reference.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "HandController.h"
#include "hal.h"

class ArduinoJsonDocumentTag;  // implementation detail, not used in this header

class Communication {
  public:
    static constexpr size_t kMaxLineLength = 768;

    Communication(HandController& hand, ITransport& transport);

    void begin(uint32_t now_ms);

    // Call from the main loop. Never blocks on I/O.
    void tick(uint32_t now_ms);

    // Parse and execute one JSON line. Public so tests can inject frames.
    void processLine(const char* line, uint32_t now_ms);

    uint32_t telemetryPeriodMs() const { return telemetry_period_ms_; }
    void setTelemetryPeriodMs(uint32_t ms) { telemetry_period_ms_ = ms; }

  private:
    HandController& hand_;
    ITransport& transport_;
    uint32_t last_telemetry_ms_;
    uint32_t telemetry_period_ms_;

    void handleRequest(const char* line, uint32_t now_ms);
    void emitEvents(uint32_t now_ms);
    void sendTelemetry(uint32_t now_ms);
    void sendConfig(long id, bool has_id);
    void sendGestures(long id, bool has_id);
    void sendPong(long id, bool has_id, uint32_t now_ms);
    void sendHello(long id, bool has_id);

    void sendOk(long id, bool has_id, const char* command, const char* message,
                float value = 0.0f, bool has_value = false);
    void sendError(long id, bool has_id, const char* command, const char* code, const char* message);
    void sendResult(long id, bool has_id, const char* command, const OpResult& result);
    void sendDocument(void* json_document);  // JsonDocument*, hidden from header users
};
