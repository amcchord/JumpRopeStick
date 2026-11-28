#include "bridge_estop_controller.h"

namespace jrs {
namespace bridge {

namespace {

inline bool due(uint32_t nowMs, uint32_t atMs) { return (int32_t)(nowMs - atMs) >= 0; }
// a is at or after b
inline bool atOrAfter(uint32_t a, uint32_t b) { return (int32_t)(a - b) >= 0; }
inline bool after(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }

}  // namespace

void EstopController::pressEstop(uint32_t nowMs) {
    _state = State::EstopPending;
    _requestedMs = nowMs;
    _nextSendMs = nowMs;
    _attempts = 0;
    _rejectStatus = 0;
    forgetSeqs();
}

void EstopController::requestClear(uint32_t nowMs, bool connected) {
    if (!connected) {
        // Never queue a clear for later. This also cancels an undelivered e-stop.
        finish(Outcome::ClearNoLink, nowMs);
        return;
    }
    _state = State::ClearPending;
    _requestedMs = nowMs;
    _nextSendMs = nowMs;
    _attempts = 0;
    _rejectStatus = 0;
    forgetSeqs();
}

uint8_t EstopController::poll(uint32_t nowMs, bool connected, const TelemetryPeek& peek) {
    switch (_state) {
        case State::Idle:
            return ACT_NONE;

        case State::EstopPending:
            if (!connected) {
                return ACT_NONE;  // stay pending; delivered on (re)connect
            }
            if (peek.estopActive(nowMs) && atOrAfter(peek.lastStateAtMs(), _requestedMs)) {
                finish(Outcome::EstopConfirmed, nowMs);
                return ACT_NONE;
            }
            return due(nowMs, _nextSendMs) ? (uint8_t)ACT_ESTOP : (uint8_t)ACT_NONE;

        case State::ClearPending: {
            if (!connected) {
                finish(Outcome::ClearNoLink, nowMs);
                return ACT_NONE;
            }
            uint8_t m;
            if (_attempts > 0 && peek.mode(nowMs, m) && !peek.estopActive(nowMs) &&
                after(peek.lastStateAtMs(), _requestedMs)) {
                finish(Outcome::ClearConfirmed, nowMs);
                return ACT_NONE;
            }
            if (!due(nowMs, _nextSendMs)) {
                return ACT_NONE;
            }
            if (_attempts >= CLEAR_MAX_ATTEMPTS) {
                finish(Outcome::ClearTimedOut, nowMs);
                return ACT_NONE;
            }
            return ACT_CLEAR_ESTOP;
        }
    }
    return ACT_NONE;
}

void EstopController::onSent(uint8_t action, uint16_t seq, bool ok, uint32_t nowMs) {
    const bool current = (action == ACT_ESTOP && _state == State::EstopPending) ||
                         (action == ACT_CLEAR_ESTOP && _state == State::ClearPending);
    if (!current) {
        return;
    }
    if (ok) {
        recordSeq(seq, action);
        _attempts++;
        _sent++;
        _nextSendMs = nowMs + (action == ACT_ESTOP ? ESTOP_RETRY_MS : CLEAR_RETRY_MS);
    } else {
        _nextSendMs = nowMs + 20;  // stack busy: try again shortly
    }
}

void EstopController::onRobotMessage(const uint8_t* msg, size_t len, uint32_t nowMs) {
    MsgHeader h;
    if (_state == State::Idle || !parseHeader(msg, len, h) || h.type != MSG_ACK || !isBridgeSeq(h.seq)) {
        return;
    }
    AckPayload a;
    uint8_t action;
    if (!readPayload(msg, len, a) || a.for_type != MSG_ACTION || !findSeq(h.seq, action)) {
        return;
    }
    if (action == ACT_ESTOP && _state == State::EstopPending) {
        if (a.status == ST_OK) {
            finish(Outcome::EstopConfirmed, nowMs);
        } else {
            _rejectStatus = a.status;  // keep retrying: e-stop must get through
        }
    } else if (action == ACT_CLEAR_ESTOP && _state == State::ClearPending) {
        if (a.status == ST_OK) {
            finish(Outcome::ClearConfirmed, nowMs);
        } else {
            _rejectStatus = a.status;
            finish(Outcome::ClearRejected, nowMs);
        }
    }
}

void EstopController::finish(Outcome o, uint32_t nowMs) {
    _state = State::Idle;
    _outcome = o;
    _newOutcome = o;
    _outcomeMs = nowMs;
    forgetSeqs();
}

void EstopController::recordSeq(uint16_t seq, uint8_t action) {
    _seqs[_seqHead] = seq;
    _seqActions[_seqHead] = action;
    _seqHead = (_seqHead + 1) % SEQ_HISTORY;
    if (_seqCount < SEQ_HISTORY) {
        _seqCount++;
    }
}

bool EstopController::findSeq(uint16_t seq, uint8_t& action) const {
    for (size_t i = 0; i < _seqCount; i++) {
        size_t idx = (_seqHead + SEQ_HISTORY - 1 - i) % SEQ_HISTORY;
        if (_seqs[idx] == seq) {
            action = _seqActions[idx];
            return true;
        }
    }
    return false;
}

}  // namespace bridge
}  // namespace jrs
