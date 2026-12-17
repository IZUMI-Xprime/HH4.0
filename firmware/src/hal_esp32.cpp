#include "hal_esp32.h"

#include <cstring>
#include <driver/gpio.h>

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
    static bool adc_globals_configured = false;
    if (!adc_globals_configured) {
        analogReadResolution(hw::kAdcResolutionBits);
        // Set global attenuation before initializing channels so ESP32-C6
        // curve-fitting eFuse calibration matches ADC_6db (0..1900 mV).
        analogSetAttenuation(ADC_6db);
        adc_globals_configured = true;
    }
    // Prime the channel via analogReadMilliVolts so periman attaches it to
    // ESP32_BUS_TYPE_ADC_ONESHOT (do not call pinMode(INPUT), which detaches ADC).
    (void)analogReadMilliVolts(pin);
    analogSetPinAttenuation(pin, ADC_6db);
    // Keep a weak ~45 kohm internal pull-down enabled so an unconnected/bare
    // controller board does not float CS_1..5 into false overcurrent faults,
    // while adding only ~2% divider attenuation against the 1 kohm sense tap.
    gpio_pulldown_en(static_cast<gpio_num_t>(pin));
}

uint16_t Esp32AdcInput::readRaw(uint8_t pin) {
    // Average 4 fast eFuse-calibrated millivolt reads and scale to 0..4095
    // against hw::kAdcFullScaleVolts so CurrentMonitor recovers calibrated Volts.
    uint32_t mv_sum = 0;
    constexpr uint8_t kSamples = 4;
    for (uint8_t i = 0; i < kSamples; ++i) {
        mv_sum += analogReadMilliVolts(pin);
    }
    const float mv = static_cast<float>(mv_sum) / static_cast<float>(kSamples);
    const float full_scale_mv = hw::kAdcFullScaleVolts * 1000.0f;
    if (full_scale_mv <= 0.0f) return 0;
    float scaled = (mv / full_scale_mv) * static_cast<float>(hw::kAdcMaxCount);
    if (scaled < 0.0f) scaled = 0.0f;
    if (scaled > static_cast<float>(hw::kAdcMaxCount)) {
        scaled = static_cast<float>(hw::kAdcMaxCount);
    }
    return static_cast<uint16_t>(scaled + 0.5f);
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
#if ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
    // Allocate large HWCDC buffers before Serial.begin() so ~5 KB telemetry
    // frames and 767-byte commands fit cleanly without truncation or blocking.
    Serial.setRxBufferSize(2048);
    Serial.setTxBufferSize(16384);
    Serial.setTxTimeoutMs(10);
#endif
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
    WiFiClient client = server_.accept();
    if (!client) return;
    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        if (!tcp_clients_[i]) {
            client.setNoDelay(true);
            tcp_clients_[i] = client;
            tcp_buf_[i].length = 0;
            tcp_buf_[i].overflow = false;
            return;
        }
    }
    client.stop();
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
    const size_t len = std::strlen(line);
    if (len == 0) return;

#if ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
    // Only emit a complete JSON line if the HWCDC ring buffer can hold it all,
    // preventing half-written frames or orphaned newlines on host backpressure.
    if (Serial.availableForWrite() >= static_cast<int>(len + 1)) {
        Serial.write(reinterpret_cast<const uint8_t*>(line), len);
        Serial.write('\n');
    }
#else
    Serial.println(line);
#endif

    for (uint8_t i = 0; i < kMaxTcpClients; ++i) {
        if (tcp_clients_[i] && tcp_clients_[i].connected()) {
            tcp_clients_[i].println(line);
        }
    }
}
