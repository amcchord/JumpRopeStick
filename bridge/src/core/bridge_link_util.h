// =============================================================================
// Small portable helpers for the bridge's BLE central and screen
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace jrs {
namespace bridge {

// -----------------------------------------------------------------------------
// Robot selection
// -----------------------------------------------------------------------------
// A JRS robot advertises the JRS service UUID (and is named "JRS-XXXX").
bool isJrsDevice(bool advertisesService, const char* name);

// Parse "aa:bb:cc:dd:ee:ff" (or '-' separated, any case; text is MSB first as
// printed) into `out` LSB first (NimBLE / BridgeStatusPayload order).
bool parseAddress(const char* text, uint8_t out[6]);
// Format an LSB-first address as "AA:BB:CC:DD:EE:FF" (out >= 18 bytes).
void formatAddress(const uint8_t addr[6], char* out, size_t outSize);

// Does an advertising JRS device match the connect filter?
//   ""                    -> any JRS robot (first one found wins)
//   "aa:bb:cc:dd:ee:ff"   -> that address
//   anything else         -> exact robot name, case-insensitive ("JRS-1A2B")
bool matchesTarget(const char* filter, bool advertisesService, const char* name, const uint8_t addr[6]);

// -----------------------------------------------------------------------------
// Reconnect backoff: initial, x2 each failure, capped.
// -----------------------------------------------------------------------------
class Backoff {
public:
    Backoff(uint32_t initialMs, uint32_t maxMs) : _initialMs(initialMs), _maxMs(maxMs), _nextMs(initialMs) {}
    // Delay before the next attempt; grows for the following call.
    uint32_t next();
    void reset() {
        _nextMs = _initialMs;
        _failures = 0;
    }
    uint32_t failures() const { return _failures; }

private:
    uint32_t _initialMs;
    uint32_t _maxMs;
    uint32_t _nextMs;
    uint32_t _failures = 0;
};

// -----------------------------------------------------------------------------
// Message-rate meter for the screen (counts per second over ~1 s windows).
// -----------------------------------------------------------------------------
class RateMeter {
public:
    // Feed the current monotonically increasing count.
    void update(uint32_t count, uint32_t nowMs);
    float perSecond() const { return _rate; }

private:
    bool _started = false;
    uint32_t _lastCount = 0;
    uint32_t _lastMs = 0;
    float _rate = 0.0f;
};

// "1:23:45" / "2d 03:04:05" style uptime (out >= 16 bytes).
void formatUptime(uint32_t ms, char* out, size_t outSize);

}  // namespace bridge
}  // namespace jrs
