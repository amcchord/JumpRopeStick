// =============================================================================
// JumpRopeStick serial framing: COBS + CRC-16/CCITT-FALSE
// =============================================================================
// Used on the USB serial link between the host computer and the M5Stack Core2
// bridge (and by WiFi-less test harnesses). BLE does not use this framing; it
// carries raw messages (see protocol.h).
//
// Wire frame:  0x00 || COBS( message || crc16_le(message) ) || 0x00
//
//   - message:  MsgHeader + payload, 4..MAX_MESSAGE bytes
//   - crc16:    CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection,
//               xorout 0x0000) over the message bytes, appended little-endian
//   - 0x00:     frame delimiter. COBS guarantees no zero bytes inside a frame,
//               so a receiver can resynchronise after garbage (e.g. ESP32 boot
//               ROM output) by discarding bytes until the next 0x00. Senders
//               emit a delimiter both before and after each frame so a frame
//               is never glued to preceding noise; receivers ignore empty
//               frames (two delimiters in a row).
//
// Header-only, allocation-free, no platform dependencies.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

namespace jrs {

// CRC-16/CCITT-FALSE. Check value: crc16("123456789") == 0x29B1.
inline uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

// Worst-case COBS output size for `len` input bytes (excluding delimiter).
inline constexpr size_t cobsMaxEncoded(size_t len) { return len + (len / 254) + 1; }

// Largest frame on the wire: leading delimiter + COBS(MAX_MESSAGE + 2 CRC bytes) + delimiter.
constexpr size_t MAX_FRAME = cobsMaxEncoded(MAX_MESSAGE + 2) + 2;

// COBS-encode `len` bytes from `in` into `out` (capacity `cap`).
// Does NOT append the 0x00 delimiter. Returns encoded length or 0 on overflow.
inline size_t cobsEncode(const uint8_t* in, size_t len, uint8_t* out, size_t cap) {
    if (cap < cobsMaxEncoded(len)) {
        return 0;
    }
    size_t codeIdx = 0;
    size_t outIdx = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++) {
        if (in[i] == 0) {
            out[codeIdx] = code;
            codeIdx = outIdx++;
            code = 1;
        } else {
            out[outIdx++] = in[i];
            code++;
            if (code == 0xFF) {
                out[codeIdx] = code;
                codeIdx = outIdx++;
                code = 1;
            }
        }
    }
    out[codeIdx] = code;
    return outIdx;
}

// COBS-decode `len` bytes (no delimiter) from `in` into `out` (capacity `cap`).
// Returns decoded length, or 0 on malformed input / overflow.
// (A valid encoding of an empty input decodes to length 0 too; frames are never empty.)
inline size_t cobsDecode(const uint8_t* in, size_t len, uint8_t* out, size_t cap) {
    size_t inIdx = 0;
    size_t outIdx = 0;
    while (inIdx < len) {
        uint8_t code = in[inIdx++];
        if (code == 0) {
            return 0;  // zero byte inside a frame is invalid
        }
        for (uint8_t i = 1; i < code; i++) {
            if (inIdx >= len || outIdx >= cap) {
                return 0;
            }
            uint8_t b = in[inIdx++];
            if (b == 0) {
                return 0;
            }
            out[outIdx++] = b;
        }
        if (code != 0xFF && inIdx < len) {
            if (outIdx >= cap) {
                return 0;
            }
            out[outIdx++] = 0;
        }
    }
    return outIdx;
}

// Encode a complete wire frame for `msg` (header + payload) into `out`:
// leading 0x00, COBS(msg + CRC), trailing 0x00. Returns bytes written, or 0 on error.
inline size_t encodeFrame(const uint8_t* msg, size_t msgLen, uint8_t* out, size_t cap) {
    if (msgLen < HEADER_SIZE || msgLen > MAX_MESSAGE) {
        return 0;
    }
    uint8_t tmp[MAX_MESSAGE + 2];
    for (size_t i = 0; i < msgLen; i++) {
        tmp[i] = msg[i];
    }
    uint16_t crc = crc16(msg, msgLen);
    tmp[msgLen] = (uint8_t)(crc & 0xFF);
    tmp[msgLen + 1] = (uint8_t)(crc >> 8);
    if (cap < 2) {
        return 0;
    }
    out[0] = 0x00;
    size_t n = cobsEncode(tmp, msgLen + 2, out + 1, cap - 2);
    if (n == 0) {
        return 0;
    }
    out[n + 1] = 0x00;
    return n + 2;
}

// Streaming frame decoder. Feed it bytes as they arrive; it returns a complete,
// CRC-checked message when one is available. Empty frames are ignored silently;
// anything else that fails COBS/CRC is counted in crcErrors().
//
//   jrs::FrameDecoder dec;
//   while (serial.available()) {
//       const uint8_t* msg; size_t len;
//       if (dec.push(serial.read(), msg, len)) handle(msg, len);
//   }
class FrameDecoder {
public:
    // Push one byte. Returns true when `msg`/`len` hold a valid message
    // (valid until the next push()).
    bool push(uint8_t byte, const uint8_t*& msg, size_t& len) {
        if (byte != 0x00) {
            if (_rawLen < sizeof(_raw)) {
                _raw[_rawLen++] = byte;
            } else {
                _overflow = true;
            }
            return false;
        }
        // Delimiter: try to decode what we have.
        bool ok = false;
        if (_overflow) {
            _overflows++;
        } else if (_rawLen > 0) {
            size_t n = cobsDecode(_raw, _rawLen, _msg, sizeof(_msg));
            if (n >= HEADER_SIZE + 2) {
                size_t body = n - 2;
                uint16_t want = (uint16_t)(_msg[body] | (_msg[body + 1] << 8));
                if (crc16(_msg, body) == want) {
                    msg = _msg;
                    len = body;
                    _frames++;
                    ok = true;
                } else {
                    _crcErrors++;
                }
            } else {
                _crcErrors++;  // undecodable / too short (counts garbage too)
            }
        }
        _rawLen = 0;
        _overflow = false;
        return ok;
    }

    void reset() {
        _rawLen = 0;
        _overflow = false;
    }

    uint32_t frames() const { return _frames; }
    uint32_t crcErrors() const { return _crcErrors; }
    uint32_t overflows() const { return _overflows; }

private:
    uint8_t _raw[MAX_FRAME];
    uint8_t _msg[MAX_MESSAGE + 2];
    size_t _rawLen = 0;
    bool _overflow = false;
    uint32_t _frames = 0;
    uint32_t _crcErrors = 0;
    uint32_t _overflows = 0;
};

}  // namespace jrs
