#include "hal_esp32.h"

#include <cstring>

#include "ServoManager.h"
#include "hardware_config.h"

// ---------------------------------------------------------------------------
// PWM
// ---------------------------------------------------------------------------
Esp32PwmOutput::Esp32PwmOutput() : pin_(0), frequency_hz_(50), resolution_bits_(14), attached_(false) {}

bool Esp32PwmOutput::attach(uint8_t pin, uint32_t frequency_hz, uint8_t resolution_bits) {
    if (attached_) detach();
    pin_ = pin;
    frequency_hz_ = frequency_hz;
    resolution_bits_ = resolution_bits;
    // ledcAttach selects a free LEDC channel/timer and checks frequency vs
    // resolution against the ESP32-C6 limits.
    attached_ = ledcAttach(pin_, frequency_hz_, resolution_bits_);
    return attached_;
}

bool Esp32PwmOutput::writePulseUs(uint32_t pulse_us) {
    if (!attached_) return false;
    const uint32_t duty = ServoManager::pulseToDuty(pulse_us, frequency_hz_, resolution_bits_);
    return ledcWrite(pin_, duty);
}

void Esp32PwmOutput::detach() {
    if (!attached_) return;
    ledcDetach(pin_);
    attached_ = false;
}

// ---------------------------------------------------------------------------
// ADC
// ---------------------------------------------------------------------------
void Esp32AdcInput::beginPin(uint8_t pin) {
    pinMode(pin, INPUT);
    analogReadResolution(hw::kAdcResolutionBits);
    // 6 dB attenuation: ESP32-C6 nominal 0..1.9 V, a good fit for the 0..0.40 V
    // shunt signal at the conservative 0.70 A limit. See hardware_config.h.
    analogSetPinAttenuation(pin, ADC_6db);
}

uint16_t Esp32AdcInput::readRaw(uint8_t pin) {
    return static_cast<uint16_t>(analogRead(pin));
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------
BridgeTransport::BridgeTransport(uint16_t tcp_port)
    : tcp_port_(tcp_port),
      server_(tcp_port),
      server_started_(false),
      wifi_configured_(false),
      last_wifi_retry_ms_(0),
      serial_overflows_(0),
      tcp_read_cursor_(0) {
    serial_buf_.length = 0;
    serial_buf_.overflow = false;
    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        tcp_buf_[i].length = 0;
        tcp_buf_[i].overflow = false;
    }
}

void BridgeTransport::begin(uint32_t serial_baud, const char* wifi_ssid, const char* wifi_password) {
    Serial.begin(serial_baud);
    wifi_configured_ = wifi_ssid != nullptr && wifi_ssid[0] != '\0';
    if (wifi_configured_) {
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);
        WiFi.begin(wifi_ssid, wifi_password != nullptr ? wifi_password : "");
    }
}

void BridgeTransport::service(uint32_t now_ms) {
    if (wifi_configured_) {
        if (WiFi.status() == WL_CONNECTED) {
            if (!server_started_) {
                server_.begin();
                server_.setNoDelay(true);
                server_started_ = true;
            }
            acceptClients();
        } else if (static_cast<uint32_t>(now_ms - last_wifi_retry_ms_) > 10000) {
            last_wifi_retry_ms_ = now_ms;
            WiFi.reconnect();
        }
    }
    pruneClients();
}

void BridgeTransport::acceptClients() {
    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        if (tcp_clients_[i]) return;  // keep one active command client at a time
    }
    WiFiClient client = server_.accept();
    if (!client) return;
    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        if (!tcp_clients_[i]) {
            client.setNoDelay(true);
            tcp_clients_[i] = client;
            tcp_buf_[i].length = 0;
            tcp_buf_[i].overflow = false;
            break;
        }
    }
}

void BridgeTransport::pruneClients() {
    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        if (tcp_clients_[i] && (!tcp_clients_[i].connected())) {
            tcp_clients_[i].stop();
            tcp_buf_[i].length = 0;
            tcp_buf_[i].overflow = false;
        }
    }
}

uint8_t BridgeTransport::tcpClientCount() const {
    // WiFiClient::connected() is non-const in some cores; count sockets that
    // were accepted and not yet stopped by checking operator bool.
    uint8_t n = 0;
    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        if (const_cast<WiFiClient&>(tcp_clients_[i])) ++n;
    }
    return n;
}

int BridgeTransport::pollStream(Stream& stream, LineBuffer& buffer, char* out, size_t maxLen) {
    while (stream.available() > 0) {
        const int c = stream.read();
        if (c < 0) break;
        if (c == '\r') continue;
        if (c == '\n') {
            if (buffer.overflow) {
                buffer.overflow = false;
                buffer.length = 0;
                return -1;
            }
            if (buffer.length == 0) continue;  // ignore blank lines
            size_t n = buffer.length;
            if (n > maxLen - 1) n = maxLen - 1;
            std::memcpy(out, buffer.data, n);
            out[n] = '\0';
            buffer.length = 0;
            return 1;
        }
        if (buffer.length < sizeof(buffer.data) - 1) {
            buffer.data[buffer.length++] = static_cast<char>(c);
        } else {
            buffer.overflow = true;
        }
    }
    return 0;
}

int BridgeTransport::readLine(char* out, size_t maxLen) {
    if (out == nullptr || maxLen < 2) return -1;

    // Arduino USB CDC serial has priority.
    const int serial_result = pollStream(Serial, serial_buf_, out, maxLen);
    if (serial_result == -1) {
        ++serial_overflows_;
        return -1;
    }
    if (serial_result == 1) return 1;

    // Then poll each connected TCP client in round-robin order.
    for (uint8_t n = 0; n < kMaxTcpClients; ++n) {
        const uint8_t i = static_cast<uint8_t>((tcp_read_cursor_ + n) % kMaxTcpClients);
        if (!tcp_clients_[i] || !tcp_clients_[i].connected()) continue;
        const int result = pollStream(tcp_clients_[i], tcp_buf_[i], out, maxLen);
        if (result == 1) {
            tcp_read_cursor_ = static_cast<uint8_t>((i + 1) % kMaxTcpClients);
            return 1;
        }
        if (result == -1) {
            tcp_read_cursor_ = static_cast<uint8_t>((i + 1) % kMaxTcpClients);
            return -1;
        }
    }
    return 0;
}

void BridgeTransport::writeLine(const char* line) {
    if (line == nullptr) return;
    Serial.println(line);
    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        if (tcp_clients_[i] && tcp_clients_[i].connected()) {
            tcp_clients_[i].println(line);
        }
    }
}
