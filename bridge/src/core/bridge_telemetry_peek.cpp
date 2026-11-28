#include "bridge_telemetry_peek.h"

#include <string.h>

namespace jrs {
namespace bridge {

namespace {

// Newer of two bridge timestamps (wrap-safe for spans < 24 days).
inline bool newer(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }

void copyName(char* dst, size_t dstSize, const char* src, size_t srcSize) {
    size_t n = 0;
    while (n < srcSize && n + 1 < dstSize && src[n] != '\0') {
        dst[n] = src[n];
        n++;
    }
    dst[n] = '\0';
}

}  // namespace

bool TelemetryPeek::onRobotMessage(const uint8_t* msg, size_t len, uint32_t nowMs) {
    MsgHeader h;
    if (!parseHeader(msg, len, h)) {
        return false;
    }
    switch (h.type) {
        case MSG_TELEM: {
            if (h.flags & HF_REPLAY) {
                return false;  // history, not live state
            }
            uint32_t before = _v.telemMsgs;
            onTelem(msg, len, nowMs);
            return _v.telemMsgs != before;
        }
        case MSG_STATUS: {
            StatusPayload st;
            if (!readPayload(msg, len, st)) {
                return false;
            }
            _v.status = st;
            _v.statusValid = true;
            _v.statusAtMs = nowMs;
            return true;
        }
        case MSG_INFO: {
            InfoPayload info;
            if (!readPayload(msg, len, info)) {
                return false;
            }
            _v.infoValid = true;
            _v.protocolVersion = info.protocol_version;
            _v.schemaHash = info.schema_hash;
            _v.schemaMismatch = info.schema_hash != telemetry::SCHEMA_HASH;
            if (_v.schemaMismatch) {
                _v.telemValid = false;  // what we decoded so far may be wrong too
            }
            copyName(_v.fwVersion, sizeof(_v.fwVersion), info.fw_version, sizeof(info.fw_version));
            copyName(_v.name, sizeof(_v.name), info.name, sizeof(info.name));
            return true;
        }
        default:
            return false;
    }
}

void TelemetryPeek::onTelem(const uint8_t* msg, size_t len, uint32_t nowMs) {
    TelemHeader th;
    if (_v.schemaMismatch || !readPayload(msg, len, th)) {
        _v.telemRejected++;
        return;
    }
    // Samples may grow by appending fields (docs/telemetry.md), so accept any
    // stride >= SAMPLE_SIZE and read the known prefix.
    const size_t stride = th.sample_size;
    const size_t start = HEADER_SIZE + sizeof(TelemHeader);
    if (th.count == 0 || stride < telemetry::SAMPLE_SIZE || start + (size_t)th.count * stride > len) {
        _v.telemRejected++;
        return;
    }
    telemetry::Sample s;
    memcpy(&s, msg + start + (size_t)(th.count - 1) * stride, sizeof(s));  // newest sample
    _v.telemValid = true;
    _v.telemAtMs = nowMs;
    _v.telemSeq = s.seq;
    _v.mode = s.mode;
    _v.input = s.input;
    _v.flags = s.flags;
    _v.pitchRad = s.pitch_rad;
    _v.vbusV = s.vbus_v;
    _v.telemMsgs++;
}

bool TelemetryPeek::mode(uint32_t nowMs, uint8_t& out) const {
    bool t = telemFresh(nowMs);
    bool s = statusFresh(nowMs);
    if (t && (!s || !newer(_v.statusAtMs, _v.telemAtMs))) {
        out = _v.mode;
        return true;
    }
    if (s) {
        out = _v.status.mode;
        return true;
    }
    return false;
}

bool TelemetryPeek::estopActive(uint32_t nowMs) const {
    uint8_t m;
    if (mode(nowMs, m) && m == telemetry::MODE_ESTOP) {
        return true;
    }
    return telemFresh(nowMs) && (_v.flags & telemetry::FLAG_ESTOP) && !newer(_v.statusAtMs, _v.telemAtMs);
}

bool TelemetryPeek::leaseHeld(uint32_t nowMs) const {
    bool t = telemFresh(nowMs);
    bool s = statusFresh(nowMs);
    if (t && (!s || !newer(_v.statusAtMs, _v.telemAtMs))) {
        return (_v.flags & telemetry::FLAG_LINK_CONTROL) != 0;
    }
    return s && _v.status.lease != 0;
}

uint32_t TelemetryPeek::lastStateAtMs() const {
    if (_v.telemValid && _v.statusValid) {
        return newer(_v.telemAtMs, _v.statusAtMs) ? _v.telemAtMs : _v.statusAtMs;
    }
    if (_v.telemValid) {
        return _v.telemAtMs;
    }
    return _v.statusValid ? _v.statusAtMs : 0;
}

const char* modeName(uint8_t mode) {
    // Mirrors shared/telemetry_schema.json "enums.mode" (checked by
    // tests/native/bridge_telemetry_peek_test.cpp against SCHEMA_JSON).
    switch (mode) {
        case telemetry::MODE_IDLE: return "idle";
        case telemetry::MODE_SELF_RIGHT_PREP: return "self_right_prep";
        case telemetry::MODE_SELF_RIGHT_PUSH: return "self_right_push";
        case telemetry::MODE_ND_SELF_RIGHT: return "nd_self_right";
        case telemetry::MODE_ND_TIPPING: return "nd_tipping";
        case telemetry::MODE_ND_BALANCING: return "nd_balancing";
        case telemetry::MODE_ND_EXITING: return "nd_exiting";
        case telemetry::MODE_GROUND_SLAP: return "ground_slap";
        case telemetry::MODE_ESTOP: return "estop";
        case telemetry::MODE_OTA: return "ota";
        default: return "unknown";
    }
}

}  // namespace bridge
}  // namespace jrs
