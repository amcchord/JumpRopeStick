// =============================================================================
// Telemetry + event rings (portable robot core, jrs::robot)
// =============================================================================
// TelemetryRing: the last N telemetry::Sample records (100 Hz; ~60 s in PSRAM
// on the robot). One producer (control loop) and any number of readers (link
// streaming, DUMP, WiFi download). Every element access takes the lock for a
// single element only, so the critical section stays a ~130-byte copy.
//
// EventRing: the last N events (EventPayload + short text), same locking.
// Producers may be any thread.
//
// Sequence numbers start at 1; 0 means "none" (e.g. copySince(0, ...) = all).
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
#include "robot_lock.h"

namespace jrs {
namespace robot {

using telemetry::Sample;

class TelemetryRing {
public:
    // Attach storage for `capacity` samples. Resets the ring (seq restarts at 1).
    void init(Sample* storage, uint32_t capacity, Lockable* lock = nullptr);

    // Append a sample. Assigns and returns s.seq (also written into `s`).
    uint32_t push(Sample& s);

    uint32_t capacity() const { return _cap; }
    uint32_t newestSeq() const;  // 0 if empty
    uint32_t oldestSeq() const;  // 0 if empty
    uint32_t count() const;

    // Copy up to `max` samples with seq > sinceSeq, oldest first. If sinceSeq
    // is older than the ring, copying starts at the oldest retained sample.
    size_t copySince(uint32_t sinceSeq, Sample* out, size_t max) const;

    // Copy exactly the sample with `seq`. Returns false if it is not retained.
    bool copySeq(uint32_t seq, Sample* out) const;

private:
    uint32_t oldestLocked() const;

    Sample* _buf = nullptr;
    uint32_t _cap = 0;
    uint32_t _newest = 0;
    Lockable* _lock = nullLock();
};

constexpr size_t EVENT_TEXT_MAX = 48;

struct EventEntry {
    EventPayload ev;              // index, t_ms, code, a, b
    uint8_t textLen;
    char text[EVENT_TEXT_MAX];    // not NUL-terminated (textLen bytes)
};

class EventRing {
public:
    void init(EventEntry* storage, uint32_t capacity, Lockable* lock = nullptr);

    // Record an event; returns its index (>= 1), or 0 if the ring has no storage.
    // `text` may be nullptr; at most EVENT_TEXT_MAX bytes are kept.
    uint32_t record(uint16_t code, float a, float b, uint32_t tMs, const char* text = nullptr,
                    size_t textLen = (size_t)-1);

    uint32_t capacity() const { return _cap; }
    uint32_t newestIndex() const;  // 0 if empty
    uint32_t oldestIndex() const;  // 0 if empty

    // Copy up to `max` events with index > sinceIndex, oldest first.
    size_t copySince(uint32_t sinceIndex, EventEntry* out, size_t max) const;

private:
    uint32_t oldestLocked() const;

    EventEntry* _buf = nullptr;
    uint32_t _cap = 0;
    uint32_t _newest = 0;
    Lockable* _lock = nullLock();
};

// Event name as used in the telemetry schema ("mode_change", ...), or "unknown".
const char* eventName(uint16_t code);

}  // namespace robot
}  // namespace jrs
