#pragma once
// ==============================================================================
// NIHILO-1 — Binary COBS + CRC16-CCITT Serial HIL Protocol (Pure C++17)
// Exact mirror of sim/flight_sim/fc_bridge.py ESP32SerialHIL.
// Zero dynamic allocation, non-blocking byte-by-byte parser.
// ==============================================================================

#include "../core/types.hpp"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace nihilo {

inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                  : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

inline size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out) {
    size_t read_idx = 0, write_idx = 1, code_idx = 0;
    uint8_t code = 1;
    while (read_idx < len) {
        if (in[read_idx] == 0) {
            out[code_idx] = code;
            code = 1;
            code_idx = write_idx++;
            read_idx++;
        } else {
            out[write_idx++] = in[read_idx++];
            code++;
            if (code == 0xFF) {
                out[code_idx] = code;
                code = 1;
                code_idx = write_idx++;
            }
        }
    }
    out[code_idx] = code;
    out[write_idx++] = 0x00; // Frame delimiter
    return write_idx;
}

inline size_t cobs_decode(const uint8_t* in, size_t len, uint8_t* out) {
    size_t read_idx = 0, write_idx = 0;
    while (read_idx < len) {
        uint8_t code = in[read_idx++];
        if (code == 0) break;
        for (uint8_t i = 1; i < code && read_idx < len; ++i) {
            out[write_idx++] = in[read_idx++];
        }
        if (code < 0xFF && read_idx < len) {
            out[write_idx++] = 0;
        }
    }
    return write_idx;
}

class HilSerialCodec {
public:
    static constexpr size_t kMaxFrame = 512;

    // Feed incoming USB-Serial byte; returns true when a valid 'S' RawSensorFrame arrived
    bool feed_byte(uint8_t b, RawSensorFrame& out_raw, float& out_dt) {
        if (b == 0x00) {
            bool ok = false;
            if (rx_len_ > 4) {
                size_t dec_len = cobs_decode(rx_buf_, rx_len_, dec_buf_);
                const size_t expected = 1 + sizeof(float) + sizeof(RawSensorFrame) + 2;
                if (dec_len == expected && dec_buf_[0] == 'S') {
                    uint16_t rx_crc = static_cast<uint16_t>(dec_buf_[dec_len - 2]) |
                                      (static_cast<uint16_t>(dec_buf_[dec_len - 1]) << 8);
                    if (rx_crc == crc16_ccitt(dec_buf_, dec_len - 2)) {
                        memcpy(&out_dt, dec_buf_ + 1, sizeof(float));
                        memcpy(&out_raw, dec_buf_ + 1 + sizeof(float), sizeof(RawSensorFrame));
                        ok = true;
                    }
                }
            }
            rx_len_ = 0;
            return ok;
        }
        if (rx_len_ < kMaxFrame) {
            rx_buf_[rx_len_++] = b;
        } else {
            rx_len_ = 0; // Overflow protection
        }
        return false;
    }

    // Encode 'A' + ActuatorCmd + NavState + CRC16 into COBS frame ready for Serial.write()
    size_t encode_reply(const ActuatorCmd& cmd, const NavState& nav, uint8_t* out_encoded) {
        uint8_t raw[1 + sizeof(ActuatorCmd) + sizeof(NavState) + 2];
        raw[0] = 'A';
        memcpy(raw + 1, &cmd, sizeof(ActuatorCmd));
        memcpy(raw + 1 + sizeof(ActuatorCmd), &nav, sizeof(NavState));
        size_t payload_len = 1 + sizeof(ActuatorCmd) + sizeof(NavState);
        uint16_t crc = crc16_ccitt(raw, payload_len);
        raw[payload_len]     = static_cast<uint8_t>(crc & 0xFFu);
        raw[payload_len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);
        return cobs_encode(raw, payload_len + 2, out_encoded);
    }

private:
    uint8_t rx_buf_[kMaxFrame]  = {};
    uint8_t dec_buf_[kMaxFrame] = {};
    size_t  rx_len_ = 0;
};

} // namespace nihilo
