// =============================================================================
// EstopController - delivery logic for the Core2's E-STOP / CLEAR buttons
// =============================================================================
// * E-STOP (button A): latches "pending" immediately. While pending, the
//   bridge sends ACTION{ACT_ESTOP} every ESTOP_RETRY_MS whenever the link is
//   up, until the robot confirms (ACK ST_OK for one of our seqs, or fresh
//   STATUS/TELEM reporting e-stop). A press with no link stays pending and is
//   delivered as soon as a robot connects: a late e-stop is safe.
// * CLEAR (button B held 1 s): only sent while connected (a *late* clear
//   would be unsafe), retried up to CLEAR_MAX_ATTEMPTS until ACKed or the
//   robot reports it left e-stop. Pressing E-STOP again always wins.
//
// Usage from the link loop:
//   uint8_t act = estop.poll(now, connected, router.peek());
//   if (act) { uint16_t seq; bool ok = router.sendAction(act, &seq) == SendResult::Ok;
//              estop.onSent(act, seq, ok, now); }
// and router.setObserver(&estop) so it sees the robot's ACKs.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bridge_router.h"
#include "bridge_telemetry_peek.h"

namespace jrs {
namespace bridge {

constexpr uint32_t ESTOP_RETRY_MS = 250;
constexpr uint32_t CLEAR_RETRY_MS = 250;
constexpr uint8_t CLEAR_MAX_ATTEMPTS = 8;

class EstopController : public RobotObserver {
public:
    enum class State : uint8_t {
        Idle = 0,
        EstopPending,  // pressed, not yet confirmed by the robot
        ClearPending,  // clear requested, not yet confirmed
    };

    enum class Outcome : uint8_t {
        None = 0,
        EstopConfirmed,   // robot ACKed / reported e-stop
        ClearConfirmed,   // robot ACKed the clear / left e-stop
        ClearRejected,    // robot answered the clear with an error status
        ClearTimedOut,    // no answer after CLEAR_MAX_ATTEMPTS
        ClearNoLink,      // clear requested while disconnected (not sent)
    };

    // Button A.
    void pressEstop(uint32_t nowMs);
    // Button B held. `connected` = robot link up right now.
    void requestClear(uint32_t nowMs, bool connected);

    // Returns the ACTION to send now (ACT_ESTOP / ACT_CLEAR_ESTOP) or ACT_NONE.
    uint8_t poll(uint32_t nowMs, bool connected, const TelemetryPeek& peek);
    // Report what poll() asked for was handed to the BLE stack (or not).
    void onSent(uint8_t action, uint16_t seq, bool ok, uint32_t nowMs);

    // RobotObserver: watches ACKs for our ACTION seqs.
    void onRobotMessage(const uint8_t* msg, size_t len, uint32_t nowMs) override;

    State state() const { return _state; }
    bool estopPending() const { return _state == State::EstopPending; }
    // Last final outcome and when it happened (for the screen).
    Outcome lastOutcome() const { return _outcome; }
    uint32_t lastOutcomeMs() const { return _outcomeMs; }
    // Status of the last non-OK ACK the robot sent for one of our actions (0 = none).
    uint8_t lastRejectStatus() const { return _rejectStatus; }
    uint32_t attempts() const { return _attempts; }
    uint32_t sentCount() const { return _sent; }
    // Fetch-and-clear "something final happened" (for one-shot logs).
    Outcome takeOutcome() {
        Outcome o = _newOutcome;
        _newOutcome = Outcome::None;
        return o;
    }

private:
    static constexpr size_t SEQ_HISTORY = 8;

    void finish(Outcome o, uint32_t nowMs);
    void recordSeq(uint16_t seq, uint8_t action);
    bool findSeq(uint16_t seq, uint8_t& action) const;
    void forgetSeqs() {
        _seqCount = 0;
        _seqHead = 0;
    }

    State _state = State::Idle;
    uint32_t _requestedMs = 0;  // when the current request started
    uint32_t _nextSendMs = 0;
    uint32_t _attempts = 0;     // sends for the current request
    uint32_t _sent = 0;         // total ACTIONs handed to BLE
    uint16_t _seqs[SEQ_HISTORY] = {};
    uint8_t _seqActions[SEQ_HISTORY] = {};
    size_t _seqCount = 0;       // ring of the most recent seqs for this request
    size_t _seqHead = 0;
    uint8_t _rejectStatus = 0;
    Outcome _outcome = Outcome::None;
    Outcome _newOutcome = Outcome::None;
    uint32_t _outcomeMs = 0;
};

}  // namespace bridge
}  // namespace jrs
