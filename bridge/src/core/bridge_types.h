// =============================================================================
// JRS bridge (M5Stack Core2) - portable types shared by the core and platform code
// =============================================================================
// Everything in bridge/src/core is Arduino/NimBLE-free so it compiles into the
// host-native tests (tests/native/bridge_*_test.cpp).
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "jrs/protocol.h"

namespace jrs {
namespace bridge {

// -----------------------------------------------------------------------------
// Reserved sequence numbers
// -----------------------------------------------------------------------------
// Messages the bridge originates itself use seq 0xFF00..0xFFFF:
//   * unsolicited BRIDGE_STATUS (1 Hz) and BRIDGE_LOG to the host, and
//   * ACTION ESTOP / CLEAR_ESTOP the bridge sends to the robot from its
//     touch buttons (the robot's ACK replies carry the same seq and are
//     forwarded to the host like every other robot message).
// Replies to host requests echo the host's seq and set HF_REPLY instead.
// Host tools should choose request seqs below 0xFF00 and ignore robot replies
// whose seq is >= 0xFF00.
constexpr uint16_t BRIDGE_SEQ_FIRST = 0xFF00;
constexpr uint16_t BRIDGE_SEQ_LAST = 0xFFFF;

inline constexpr bool isBridgeSeq(uint16_t seq) { return seq >= BRIDGE_SEQ_FIRST; }

// Rolling generator over the reserved range.
class SeqGenerator {
public:
    uint16_t next() {
        uint16_t s = _next;
        _next = (_next == BRIDGE_SEQ_LAST) ? BRIDGE_SEQ_FIRST : (uint16_t)(_next + 1);
        return s;
    }

private:
    uint16_t _next = BRIDGE_SEQ_FIRST;
};

// ActionPayload::arg0 value the bridge sets on its own ESTOP / CLEAR_ESTOP so the
// robot can attribute them (EV_ESTOP source 1 = "bridge screen").
constexpr float ACTION_SOURCE_BRIDGE_SCREEN = 1.0f;

// -----------------------------------------------------------------------------
// Sizes
// -----------------------------------------------------------------------------
constexpr size_t ROBOT_NAME_LEN = sizeof(BridgeStatusPayload::robot_name);  // 16
// A connect filter is a robot name ("JRS-1A2B") or a BLE address
// ("aa:bb:cc:dd:ee:ff", 17 chars). Longer filters are rejected with ST_BAD_ARG.
constexpr size_t MAX_TARGET_LEN = 31;
// Default ATT MTU before the exchange completes.
constexpr uint16_t DEFAULT_ATT_MTU = 23;
// MTU the bridge asks for.
constexpr uint16_t PREFERRED_ATT_MTU = 517;

// Largest message that fits one BLE write/notification for a given ATT MTU.
inline constexpr size_t maxMessageForMtu(uint16_t mtu) {
    return (mtu < DEFAULT_ATT_MTU) ? (size_t)(DEFAULT_ATT_MTU - 3)
           : ((size_t)(mtu - 3) > MAX_MESSAGE ? MAX_MESSAGE : (size_t)(mtu - 3));
}

// -----------------------------------------------------------------------------
// BLE link snapshot (filled by the platform layer)
// -----------------------------------------------------------------------------
struct LinkInfo {
    uint8_t state = BL_IDLE;  // BridgeLinkState
    int8_t rssi = 0;          // dBm, 0 = unknown
    uint16_t mtu = 0;         // negotiated ATT MTU, 0 when not connected
    uint8_t addr[6] = {};     // robot address, LSB first (zero when unknown)
    char name[ROBOT_NAME_LEN + 1] = {};
};

// Result of handing one message to the BLE layer.
enum class SendResult : uint8_t {
    Ok = 0,
    NotConnected,  // no link (or it dropped while sending)
    Busy,          // stack out of buffers after a brief retry -> dropped
    TooLong,       // longer than ATT MTU - 3
};

}  // namespace bridge
}  // namespace jrs
