// ESP32-C6 hardware implementations of the HAL interfaces.
#pragma once

#include <Arduino.h>
#include <WiFi.h>

#include "hal.h"

// One LEDC PWM output. Arduino-ESP32 core 3.x uses GPIO-based LEDC calls.
class Esp32PwmOutput : public IPwmOutput {
  public:
    Esp32PwmOutput();

    bool attach(uint8_t pin, uint32_t frequency_hz, uint8_t resolution_bits) override;
    bool writePulseUs(uint32_t pulse_us) override;
    void detach() override;
    bool isAttached() const override { return attached_; }

  private:
    uint8_t pin_;
    uint32_t frequency_hz_;
    uint8_t resolution_bits_;
    bool attached_;
};

// ESP32-C6 ADC1 channel. GPIO0..GPIO6 are ADC-capable on this board.
class Esp32AdcInput : public IAdcInput {
  public:
    void beginPin(uint8_t pin) override;
    uint16_t readRaw(uint8_t pin) override;
};

// Combines USB CDC serial with one Wi-Fi TCP client into a line transport.
// Every method is non-blocking except a bounded write to a connected client.
class BridgeTransport : public ITransport {
  public:
    static constexpr size_t kLineCapacity = 768;
    static constexpr uint8_t kMaxTcpClients = 2;

    explicit BridgeTransport(uint16_t tcp_port);

    void begin(uint32_t serial_baud, const char* wifi_ssid, const char* wifi_password);
    void service(uint32_t now_ms);

    // ITransport
    int readLine(char* out, size_t maxLen) override;
    void writeLine(const char* line) override;

    bool wifiConfigured() const { return wifi_configured_; }
    bool wifiConnected() const { return WiFi.status() == WL_CONNECTED; }
    uint8_t tcpClientCount() const;
    size_t serialLineOverflows() const { return serial_overflows_; }

  private:
    struct LineBuffer {
        char data[kLineCapacity];
        size_t length;
        bool overflow;
    };

    uint16_t tcp_port_;
    WiFiServer server_;
    WiFiClient tcp_clients_[kMaxTcpClients];
    bool server_started_;
    bool wifi_configured_;
    uint32_t last_wifi_retry_ms_;
    uint32_t serial_overflows_;

    LineBuffer serial_buf_;
    LineBuffer tcp_buf_[kMaxTcpClients];
    uint8_t tcp_read_cursor_;

    int pollStream(Stream& stream, LineBuffer& buffer, char* out, size_t maxLen);
    void acceptClients();
    void pruneClients();
};
