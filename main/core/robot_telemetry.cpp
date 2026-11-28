// Telemetry and event rings (see robot_telemetry.h).
#include "robot_telemetry.h"

#include <string.h>

namespace jrs {
namespace robot {

// ---------------------------------------------------------------------------
// TelemetryRing
// ---------------------------------------------------------------------------

void TelemetryRing::init(Sample* storage, uint32_t capacity, Lockable* lock) {
    _lock = lock ? lock : nullLock();
    ScopedLock g(_lock);
    _buf = storage;
    _cap = storage ? capacity : 0;
    _newest = 0;
}

uint32_t TelemetryRing::push(Sample& s) {
    if (_cap == 0) {
        s.seq = 0;
        return 0;
    }
    ScopedLock g(_lock);
    uint32_t seq = _newest + 1;
    s.seq = seq;
    _buf[(seq - 1) % _cap] = s;
    _newest = seq;
    return seq;
}

uint32_t TelemetryRing::oldestLocked() const {
    if (_newest == 0) {
        return 0;
    }
    return (_newest > _cap) ? (_newest - _cap + 1) : 1;
}

uint32_t TelemetryRing::newestSeq() const {
    ScopedLock g(_lock);
    return _newest;
}

uint32_t TelemetryRing::oldestSeq() const {
    ScopedLock g(_lock);
    return oldestLocked();
}

uint32_t TelemetryRing::count() const {
    ScopedLock g(_lock);
    if (_newest == 0) {
        return 0;
    }
    return _newest - oldestLocked() + 1;
}

size_t TelemetryRing::copySince(uint32_t sinceSeq, Sample* out, size_t max) const {
    size_t n = 0;
    uint32_t next = sinceSeq + 1;
    while (n < max && _cap > 0) {
        ScopedLock g(_lock);
        uint32_t oldest = oldestLocked();
        if (_newest == 0 || next > _newest) {
            break;
        }
        if (next < oldest) {
            next = oldest;
        }
        out[n++] = _buf[(next - 1) % _cap];
        next++;
    }
    return n;
}

bool TelemetryRing::copySeq(uint32_t seq, Sample* out) const {
    if (seq == 0 || _cap == 0) {
        return false;
    }
    ScopedLock g(_lock);
    if (seq > _newest || seq < oldestLocked()) {
        return false;
    }
    *out = _buf[(seq - 1) % _cap];
    return true;
}

// ---------------------------------------------------------------------------
// EventRing
// ---------------------------------------------------------------------------

void EventRing::init(EventEntry* storage, uint32_t capacity, Lockable* lock) {
    _lock = lock ? lock : nullLock();
    ScopedLock g(_lock);
    _buf = storage;
    _cap = storage ? capacity : 0;
    _newest = 0;
}

uint32_t EventRing::record(uint16_t code, float a, float b, uint32_t tMs, const char* text, size_t textLen) {
    if (_cap == 0) {
        return 0;
    }
    EventEntry e;
    memset(&e, 0, sizeof(e));
    e.ev.t_ms = tMs;
    e.ev.code = code;
    e.ev.a = a;
    e.ev.b = b;
    if (text != nullptr) {
        size_t n = (textLen == (size_t)-1) ? strlen(text) : textLen;
        if (n > EVENT_TEXT_MAX) {
            n = EVENT_TEXT_MAX;
        }
        memcpy(e.text, text, n);
        e.textLen = (uint8_t)n;
    }
    ScopedLock g(_lock);
    uint32_t idx = _newest + 1;
    e.ev.index = idx;
    _buf[(idx - 1) % _cap] = e;
    _newest = idx;
    return idx;
}

uint32_t EventRing::oldestLocked() const {
    if (_newest == 0) {
        return 0;
    }
    return (_newest > _cap) ? (_newest - _cap + 1) : 1;
}

uint32_t EventRing::newestIndex() const {
    ScopedLock g(_lock);
    return _newest;
}

uint32_t EventRing::oldestIndex() const {
    ScopedLock g(_lock);
    return oldestLocked();
}

size_t EventRing::copySince(uint32_t sinceIndex, EventEntry* out, size_t max) const {
    size_t n = 0;
    uint32_t next = sinceIndex + 1;
    while (n < max && _cap > 0) {
        ScopedLock g(_lock);
        uint32_t oldest = oldestLocked();
        if (_newest == 0 || next > _newest) {
            break;
        }
        if (next < oldest) {
            next = oldest;
        }
        out[n++] = _buf[(next - 1) % _cap];
        next++;
    }
    return n;
}

// ---------------------------------------------------------------------------
// Event names (must match shared/telemetry_schema.json "events"; checked by
// tests/native/robot_telemetry_test.cpp against telemetry::SCHEMA_JSON)
// ---------------------------------------------------------------------------

const char* eventName(uint16_t code) {
    switch (code) {
        case telemetry::EV_BOOT: return "boot";
        case telemetry::EV_MODE_CHANGE: return "mode_change";
        case telemetry::EV_ESTOP: return "estop";
        case telemetry::EV_ESTOP_CLEAR: return "estop_clear";
        case telemetry::EV_LINK_CONNECT: return "link_connect";
        case telemetry::EV_LINK_DISCONNECT: return "link_disconnect";
        case telemetry::EV_LEASE_TIMEOUT: return "lease_timeout";
        case telemetry::EV_GAMEPAD_CONNECT: return "gamepad_connect";
        case telemetry::EV_GAMEPAD_DISCONNECT: return "gamepad_disconnect";
        case telemetry::EV_PARAM_SET: return "param_set";
        case telemetry::EV_MARK: return "mark";
        case telemetry::EV_MOTOR_FAULT: return "motor_fault";
        case telemetry::EV_BALANCE_ENGAGED: return "balance_engaged";
        case telemetry::EV_BALANCE_LOST: return "balance_lost";
        case telemetry::EV_TIP_TIMEOUT: return "tip_timeout";
        case telemetry::EV_ACTION: return "action";
        case telemetry::EV_OTA_BEGIN: return "ota_begin";
        case telemetry::EV_OTA_END: return "ota_end";
        case telemetry::EV_WIFI_CONNECT: return "wifi_connect";
        case telemetry::EV_WIFI_DISCONNECT: return "wifi_disconnect";
        case telemetry::EV_MOTOR_INIT: return "motor_init";
        default: return "unknown";
    }
}

}  // namespace robot
}  // namespace jrs
