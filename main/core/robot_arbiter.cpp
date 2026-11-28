// ControlArbiter implementation (see robot_arbiter.h).
#include "robot_arbiter.h"

namespace jrs {
namespace robot {

void ControlArbiter::record(uint16_t code, float a, float b, uint32_t now) {
    if (_events) {
        _events->record(code, a, b, now);
    }
}

uint8_t ControlArbiter::motion(uint8_t source, uint32_t now, uint32_t holdoffMs) {
    if (_estop) {
        return ST_ESTOPPED;
    }
    if (_owner != SRC_NONE && _owner != source) {
        return ST_BUSY;
    }
    if (_owner == SRC_NONE && _humanSeen && (now - _lastHuman) < holdoffMs) {
        return ST_NOT_ALLOWED;
    }
    if (_owner == SRC_NONE) {
        _owner = source;
        _epoch++;
    }
    _lastRefresh = now;
    return ST_OK;
}

void ControlArbiter::tick(uint32_t now, uint32_t leaseMs) {
    if (_owner == SRC_NONE) {
        return;
    }
    uint32_t age = now - _lastRefresh;
    if (age > leaseMs) {
        record(telemetry::EV_LEASE_TIMEOUT, (float)age, 0.0f, now);
        endLease(LEASE_END_TIMEOUT, now);
    }
}

void ControlArbiter::humanInput(uint32_t now, bool newPress, bool active) {
    if (active || newPress) {
        _humanSeen = true;
        _lastHuman = now;
    }
    if (newPress && _owner != SRC_NONE) {
        endLease(LEASE_END_HUMAN, now);
    }
}

void ControlArbiter::release(uint8_t source, uint32_t now) {
    if (_owner != SRC_NONE && _owner == source) {
        endLease(LEASE_END_RELEASE, now);
    }
}

void ControlArbiter::sourceLost(uint8_t source, uint32_t now) {
    if (_owner != SRC_NONE && _owner == source) {
        endLease(LEASE_END_DISCONNECT, now);
    }
}

void ControlArbiter::estop(uint8_t reasonSource, uint32_t now) {
    if (!_estop) {
        _estop = true;
        _estopLatched = true;
        _estopCount++;
        record(telemetry::EV_ESTOP, (float)reasonSource, 0.0f, now);
    }
    if (_owner != SRC_NONE) {
        endLease(LEASE_END_ESTOP, now);
    }
}

void ControlArbiter::clearEstop(uint32_t now) {
    if (_estop) {
        _estop = false;
        record(telemetry::EV_ESTOP_CLEAR, 0.0f, 0.0f, now);
    }
}

void ControlArbiter::endLease(uint8_t reason, uint32_t now) {
    (void)now;
    _owner = SRC_NONE;
    _lastEnd = reason;
    if (reason == LEASE_END_TIMEOUT || reason == LEASE_END_RELEASE || reason == LEASE_END_DISCONNECT) {
        _inputLost = true;
    }
}

bool ControlArbiter::consumeInputLost() {
    bool v = _inputLost;
    _inputLost = false;
    return v;
}

bool ControlArbiter::consumeEstopLatched() {
    bool v = _estopLatched;
    _estopLatched = false;
    return v;
}

uint8_t ControlArbiter::consumeLeaseEnd() {
    uint8_t v = _lastEnd;
    _lastEnd = LEASE_END_NONE;
    return v;
}

}  // namespace robot
}  // namespace jrs
