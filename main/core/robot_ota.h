// =============================================================================
// OtaSession - firmware update state machine (portable, jrs::robot)
// =============================================================================
// Shared by WiFi (POST /api/ota) and the link (OTA_BEGIN/DATA/END/ABORT),
// docs/protocol.md section 3.6:
//   begin(size, sha256)  only when the robot is idle; one session at a time
//   data(offset, bytes)  offset must equal bytes received so far; on mismatch
//                        ST_BAD_ARG is returned and received() tells the host
//                        where to resume
//   end()                checks size + SHA-256, finalises the image (boot
//                        partition switch is done by the flash backend)
//   tick(now)            aborts after TIMEOUT_MS without data
// Flash and hashing are injected so the logic can be tested natively. The
// session itself is not thread-safe; the robot wraps it in a mutex.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "robot_telemetry.h"

namespace jrs {
namespace robot {

class OtaFlash {
public:
    virtual ~OtaFlash() = default;
    virtual uint32_t maxImageSize() = 0;          // size of the target partition
    virtual bool begin(uint32_t size) = 0;
    virtual bool write(const uint8_t* data, size_t len) = 0;
    virtual bool finish() = 0;                    // validate image + set boot partition
    virtual void abort() = 0;
};

class OtaHasher {
public:
    virtual ~OtaHasher() = default;
    virtual void start() = 0;
    virtual void update(const uint8_t* data, size_t len) = 0;
    virtual void finish(uint8_t out[32]) = 0;
    virtual void abort() = 0;  // release resources of an unfinished hash (idempotent)
};

enum OtaSource : uint8_t {
    OTA_SRC_WIFI = 0,
    OTA_SRC_LINK = 1,
};

class OtaSession {
public:
    static constexpr uint32_t TIMEOUT_MS = 10000;

    OtaSession(OtaFlash& flash, OtaHasher& hasher) : _flash(flash), _hasher(hasher) {}
    void setEventRing(EventRing* ev) { _events = ev; }

    // Returns ST_OK, ST_BUSY (session already active), ST_NOT_ALLOWED (robot
    // not idle), ST_BAD_ARG (size 0 / too large), ST_FAILED (flash begin).
    uint8_t begin(uint32_t size, const uint8_t sha256[32], uint8_t source, bool robotIdle, uint32_t now);

    // Returns ST_OK, ST_NOT_ALLOWED (no session), ST_BAD_ARG (offset mismatch;
    // nothing written), ST_BAD_LENGTH (would exceed the announced size),
    // ST_FAILED (flash write failed; session aborted).
    uint8_t data(uint32_t offset, const uint8_t* bytes, size_t len, uint32_t now);

    // Returns ST_OK (image verified + finalised), ST_NOT_ALLOWED (no session),
    // ST_FAILED (size/hash mismatch or finalise failed; session aborted).
    uint8_t end(uint32_t now);

    void abort(uint8_t status, uint32_t now);  // no-op when idle

    // Abort after TIMEOUT_MS without activity. Returns true if it aborted.
    bool tick(uint32_t now);

    bool active() const { return _active; }
    uint8_t source() const { return _source; }
    uint32_t received() const { return _received; }
    uint32_t size() const { return _size; }
    uint8_t lastStatus() const { return _lastStatus; }  // result of the last finished session
    bool succeeded() const { return _succeeded; }

private:
    void finishSession(uint8_t status, uint32_t now);

    OtaFlash& _flash;
    OtaHasher& _hasher;
    EventRing* _events = nullptr;
    bool _active = false;
    bool _succeeded = false;
    uint8_t _source = OTA_SRC_WIFI;
    uint8_t _lastStatus = 0;
    uint32_t _size = 0;
    uint32_t _received = 0;
    uint32_t _lastActivity = 0;
    uint8_t _expected[32] = {};
};

}  // namespace robot
}  // namespace jrs
