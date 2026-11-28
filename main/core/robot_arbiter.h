// =============================================================================
// ControlArbiter - link control lease + e-stop latch (portable, jrs::robot)
// =============================================================================
// docs/protocol.md section 3.1 / 3.2:
//   * Link motion commands (GAMEPAD, ARM_TARGET, DRIVE, HEARTBEAT, motion
//     ACTIONs) take or refresh the control lease via motion().
//   * The lease expires after `link.lease_ms` without a refresh, on ACT_RELEASE,
//     or when its transport disconnects. Those endings must look like a
//     gamepad disconnect to the control code: consumeInputLost() returns true
//     once afterwards.
//   * Human wins: a new button press on a physical gamepad revokes the lease
//     (input switches back to the gamepad, no disconnect pulse). While a human
//     has been active within `link.holdoff_ms`, motion() is refused.
//   * E-stop latches until clearEstop(); while latched every motion() is
//     refused with ST_ESTOPPED and the lease is dropped. Every latch is
//     counted (consumeEstopLatched) so the control loop applies the stop
//     even if the latch was cleared before it looked.
// The arbiter is used from a single thread (the robot's control loop, which
// also runs the link dispatcher).
// =============================================================================
#pragma once

#include <stdint.h>

#include "robot_telemetry.h"

namespace jrs {
namespace robot {

enum LinkSource : uint8_t {
    SRC_NONE = 0,
    SRC_BLE = 1,   // Core2 bridge over BLE
    SRC_WIFI = 2,  // POST /api/link
};

enum LeaseEnd : uint8_t {
    LEASE_END_NONE = 0,
    LEASE_END_TIMEOUT,
    LEASE_END_RELEASE,
    LEASE_END_DISCONNECT,
    LEASE_END_HUMAN,
    LEASE_END_ESTOP,
};

class ControlArbiter {
public:
    void setEventRing(EventRing* ev) { _events = ev; }

    // Take or refresh the lease for `source`. Returns jrs::Status:
    //   ST_OK, ST_ESTOPPED, ST_BUSY (another source holds the lease),
    //   ST_NOT_ALLOWED (a human used a gamepad within holdoffMs).
    uint8_t motion(uint8_t source, uint32_t now, uint32_t holdoffMs);

    // Expire the lease if it was not refreshed within leaseMs.
    void tick(uint32_t now, uint32_t leaseMs);

    // Physical gamepad input this loop: `newPress` = a button/d-pad/misc bit
    // went from released to pressed; `active` = any input deflected/pressed.
    void humanInput(uint32_t now, bool newPress, bool active);

    void release(uint8_t source, uint32_t now);     // ACT_RELEASE (only the owner's lease)
    void sourceLost(uint8_t source, uint32_t now);  // transport disconnected

    void estop(uint8_t reasonSource, uint32_t now);  // EV_ESTOP a = source (0 link, 1 bridge, 2 gamepad, 3 internal)
    void clearEstop(uint32_t now);

    bool estopped() const { return _estop; }
    bool leaseHeld() const { return _owner != SRC_NONE; }
    uint8_t owner() const { return _owner; }
    uint32_t leaseEpoch() const { return _epoch; }  // increments whenever a new lease starts
    uint32_t lastRefreshMs() const { return _lastRefresh; }

    // True once after a lease ended by timeout / release / disconnect.
    bool consumeInputLost();
    // True once after every e-stop latch (also when ESTOP and CLEAR_ESTOP
    // arrive in the same poll, so the stop effects are never missed).
    bool consumeEstopLatched();
    uint32_t estopCount() const { return _estopCount; }
    // Reason of the most recent lease end since the last call (LEASE_END_NONE if none).
    uint8_t consumeLeaseEnd();

private:
    void endLease(uint8_t reason, uint32_t now);
    void record(uint16_t code, float a, float b, uint32_t now);

    EventRing* _events = nullptr;
    uint8_t _owner = SRC_NONE;
    uint32_t _lastRefresh = 0;
    uint32_t _epoch = 0;
    bool _estop = false;
    bool _inputLost = false;
    bool _estopLatched = false;
    uint32_t _estopCount = 0;
    uint8_t _lastEnd = LEASE_END_NONE;
    bool _humanSeen = false;
    uint32_t _lastHuman = 0;
};

}  // namespace robot
}  // namespace jrs
