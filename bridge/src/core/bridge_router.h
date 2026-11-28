// =============================================================================
// Router - the bridge's message switch (host serial <-> robot BLE)
// =============================================================================
// Single-threaded: every method is called from the bridge's link task. The
// platform layer supplies I/O through BridgeIo; nothing here touches Arduino,
// FreeRTOS or NimBLE, so it is unit-tested natively.
//
//   host bytes --FrameDecoder--> message --by type range-->
//       0x01..0x3F  -> BridgeIo::sendToRobot (or BRIDGE_ACK{type, ST_NOT_CONNECTED})
//       0x80..0xBF  -> handled locally (BRIDGE_GET_STATUS / CONNECT / DISCONNECT / SCAN)
//       otherwise   -> dropped + counted
//   robot notification (0x40..0x7F) -> encodeFrame -> BridgeIo::writeSerial
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bridge_types.h"
#include "jrs/framing.h"
#include "jrs/protocol.h"
#include "bridge_telemetry_peek.h"

namespace jrs {
namespace bridge {

// Platform hooks. Implementations must not block for long: the router runs in
// the same task that pumps serial and BLE notifications.
class BridgeIo {
public:
    virtual ~BridgeIo() = default;

    // Current BLE link snapshot (cheap; called for every robot-bound message).
    virtual void linkInfo(LinkInfo& out) = 0;
    // Write one message to the robot RX characteristic (write without response).
    // Retry briefly on stack back-pressure, then return Busy.
    virtual SendResult sendToRobot(const uint8_t* msg, size_t len) = 0;
    // Queue one complete serial frame. Never block and never write part of a
    // frame: return false if it does not fit in the TX buffer right now.
    virtual bool writeSerial(const uint8_t* frame, size_t len) = 0;
    // Local commands. Each returns a jrs::Status for the immediate BRIDGE_ACK.
    // `filter` is a NUL-terminated name or address ("" = first JRS robot).
    virtual uint8_t requestConnect(const char* filter) = 0;
    virtual uint8_t requestDisconnect() = 0;
    // Start an asynchronous scan. On ST_OK the platform later calls
    // Router::sendScanResult() for each robot and Router::sendScanDone().
    virtual uint8_t requestScan(uint16_t seq) = 0;
    virtual uint32_t nowMs() = 0;
};

// Sees every valid robot message after it is forwarded (e.g. the e-stop
// controller watching for its ACKs).
class RobotObserver {
public:
    virtual ~RobotObserver() = default;
    virtual void onRobotMessage(const uint8_t* msg, size_t len, uint32_t nowMs) = 0;
};

struct RouterCounters {
    uint32_t to_robot = 0;    // host (or bridge) messages written to the robot
    uint32_t from_robot = 0;  // robot messages written to serial
    uint32_t dropped = 0;     // total of the drop_* counters below
    // Breakdown of `dropped` (shown on the stats screen / BRIDGE_LOG):
    uint32_t drop_not_connected = 0;  // robot-bound while no link
    uint32_t drop_busy = 0;           // BLE stack back-pressure
    uint32_t drop_too_long = 0;       // robot-bound message > ATT MTU - 3
    uint32_t drop_bad_type = 0;       // host sent a type that is not host->robot/bridge
    uint32_t drop_bad_robot = 0;      // robot notification too short / wrong range
    uint32_t drop_serial_full = 0;    // serial TX buffer full (frame not written)
    uint32_t drop_external = 0;       // reported by the platform (notification queue full...)
    // Other activity
    uint32_t host_frames = 0;     // valid frames received from the host
    uint32_t local_commands = 0;  // 0x80..0xBF handled
    uint32_t frames_out = 0;      // frames written to serial (all kinds)
};

class Router {
public:
    explicit Router(BridgeIo& io) : _io(io) {}

    void setObserver(RobotObserver* obs) { _observer = obs; }

    // ---- host side ----
    void onSerialBytes(const uint8_t* data, size_t len);
    void onSerialByte(uint8_t b);
    // A decoded, CRC-checked host message (exposed for tests).
    void handleHostMessage(const uint8_t* msg, size_t len);

    // ---- robot side ----
    // One BLE notification from the robot (called from the link task, never
    // from the BLE stack's task).
    void onRobotMessage(const uint8_t* msg, size_t len);
    // Robot link went down: clear the telemetry peek.
    void onLinkDown() { _peek.reset(); }

    // ---- bridge-originated ----
    // Send a message the bridge itself originates to the robot. Uses a seq from
    // the reserved range (written to *seqOut) and counts it in to_robot.
    SendResult sendToRobotLocal(uint8_t type, const void* payload, size_t payloadLen, uint16_t* seqOut = nullptr);
    // ACTION helper (arg0 = ACTION_SOURCE_BRIDGE_SCREEN).
    SendResult sendAction(uint8_t action, uint16_t* seqOut = nullptr);

    // BRIDGE_STATUS. reply=false -> unsolicited (bridge seq, no HF_REPLY).
    bool sendStatus(uint16_t seq, bool reply);
    bool sendUnsolicitedStatus() { return sendStatus(_seq.next(), false); }
    // BRIDGE_LOG: LogPayload{t_ms, level} + tail text "[tag] text" (truncated to fit).
    bool sendLog(uint8_t level, const char* tag, const char* text);
    bool sendLog(uint8_t level, uint32_t tMs, const char* line);  // pre-formatted "[tag] text"
    // BRIDGE_ACK reply to a host request.
    bool sendBridgeAck(uint16_t seq, uint8_t forType, uint8_t status, int32_t value = 0, uint8_t extraFlags = 0);
    // BRIDGE_SCAN results (reply to the BRIDGE_SCAN request with `seq`).
    bool sendScanResult(uint16_t seq, const uint8_t addr[6], int8_t rssi, const char* name);
    bool sendScanDone(uint16_t seq, uint8_t status, int32_t count);

    // Platform-detected drops (notification ring overflow, ...).
    void addExternalDrops(uint32_t n) {
        _c.drop_external += n;
        _c.dropped += n;
    }

    void buildStatus(BridgeStatusPayload& out);

    const RouterCounters& counters() const { return _c; }
    uint32_t crcErrors() const { return _dec.crcErrors() + _dec.overflows(); }
    const TelemetryPeek& peek() const { return _peek; }
    // Bridge time of the last valid host frame (0 = never).
    uint32_t lastHostFrameMs() const { return _lastHostMs; }
    bool hostSeen() const { return _c.host_frames > 0; }

private:
    void forwardToRobot(const MsgHeader& h, const uint8_t* msg, size_t len);
    void handleLocal(const MsgHeader& h, const uint8_t* msg, size_t len);
    bool writeMessage(const uint8_t* msg, size_t len);
    bool writeBridgeMessage(uint8_t type, uint8_t flags, uint16_t seq, const void* payload, size_t payloadLen,
                            const void* tail = nullptr, size_t tailLen = 0);
    void drop(uint32_t& category) {
        category++;
        _c.dropped++;
    }

    BridgeIo& _io;
    RobotObserver* _observer = nullptr;
    FrameDecoder _dec;
    TelemetryPeek _peek;
    SeqGenerator _seq;
    RouterCounters _c;
    uint32_t _lastHostMs = 0;
    uint8_t _msg[MAX_MESSAGE];
    uint8_t _frame[MAX_FRAME];
};

}  // namespace bridge
}  // namespace jrs
