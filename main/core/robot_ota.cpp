// OtaSession implementation (see robot_ota.h).
#include "robot_ota.h"

#include <string.h>

namespace jrs {
namespace robot {

uint8_t OtaSession::begin(uint32_t size, const uint8_t sha256[32], uint8_t source, bool robotIdle, uint32_t now) {
    if (_active) {
        return ST_BUSY;
    }
    if (!robotIdle) {
        return ST_NOT_ALLOWED;
    }
    if (size == 0 || size > _flash.maxImageSize()) {
        return ST_BAD_ARG;
    }
    if (!_flash.begin(size)) {
        return ST_FAILED;
    }
    memcpy(_expected, sha256, sizeof(_expected));
    _hasher.start();
    _size = size;
    _received = 0;
    _source = source;
    _lastActivity = now;
    _active = true;
    _succeeded = false;
    if (_events) {
        _events->record(telemetry::EV_OTA_BEGIN, (float)size, (float)source, now);
    }
    return ST_OK;
}

uint8_t OtaSession::data(uint32_t offset, const uint8_t* bytes, size_t len, uint32_t now) {
    if (!_active) {
        return ST_NOT_ALLOWED;
    }
    _lastActivity = now;
    if (offset != _received) {
        return ST_BAD_ARG;
    }
    if (len == 0) {
        return ST_OK;
    }
    if ((uint64_t)_received + len > _size) {
        return ST_BAD_LENGTH;
    }
    if (!_flash.write(bytes, len)) {
        finishSession(ST_FAILED, now);
        return ST_FAILED;
    }
    _hasher.update(bytes, len);
    _received += (uint32_t)len;
    return ST_OK;
}

uint8_t OtaSession::end(uint32_t now) {
    if (!_active) {
        return ST_NOT_ALLOWED;
    }
    if (_received != _size) {
        finishSession(ST_FAILED, now);
        return ST_FAILED;
    }
    uint8_t digest[32];
    _hasher.finish(digest);
    if (memcmp(digest, _expected, sizeof(digest)) != 0) {
        finishSession(ST_FAILED, now);
        return ST_FAILED;
    }
    if (!_flash.finish()) {
        // finish() already consumed the flash handle; mark the session done.
        _active = false;
        _lastStatus = ST_FAILED;
        if (_events) {
            _events->record(telemetry::EV_OTA_END, (float)ST_FAILED, 0.0f, now);
        }
        return ST_FAILED;
    }
    _active = false;
    _succeeded = true;
    _lastStatus = ST_OK;
    if (_events) {
        _events->record(telemetry::EV_OTA_END, (float)ST_OK, 0.0f, now);
    }
    return ST_OK;
}

void OtaSession::abort(uint8_t status, uint32_t now) {
    if (_active) {
        finishSession(status, now);
    }
}

bool OtaSession::tick(uint32_t now) {
    if (_active && (now - _lastActivity) > TIMEOUT_MS) {
        finishSession(ST_TIMEOUT, now);
        return true;
    }
    return false;
}

void OtaSession::finishSession(uint8_t status, uint32_t now) {
    _flash.abort();
    _hasher.abort();
    _active = false;
    _lastStatus = status;
    if (_events) {
        _events->record(telemetry::EV_OTA_END, (float)status, 0.0f, now);
    }
}

}  // namespace robot
}  // namespace jrs
