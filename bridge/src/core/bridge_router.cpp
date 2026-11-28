#include "bridge_router.h"

#include <stdio.h>
#include <string.h>

namespace jrs {
namespace bridge {

// -----------------------------------------------------------------------------
// Host side
// -----------------------------------------------------------------------------
void Router::onSerialBytes(const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        onSerialByte(data[i]);
    }
}

void Router::onSerialByte(uint8_t b) {
    const uint8_t* msg;
    size_t len;
    if (_dec.push(b, msg, len)) {
        handleHostMessage(msg, len);
    }
}

void Router::handleHostMessage(const uint8_t* msg, size_t len) {
    MsgHeader h;
    if (!parseHeader(msg, len, h)) {
        drop(_c.drop_bad_type);
        return;
    }
    _c.host_frames++;
    _lastHostMs = _io.nowMs();

    if (isRobotBound(h.type)) {
        forwardToRobot(h, msg, len);
    } else if (isBridgeCommand(h.type)) {
        handleLocal(h, msg, len);
    } else {
        // 0x00, robot->host (0x40..0x7F) or bridge->host (0xC0..0xFF) types
        // coming *from* the host are never routed anywhere.
        drop(_c.drop_bad_type);
    }
}

void Router::forwardToRobot(const MsgHeader& h, const uint8_t* msg, size_t len) {
    LinkInfo li;
    _io.linkInfo(li);
    if (li.state != BL_CONNECTED) {
        drop(_c.drop_not_connected);
        sendBridgeAck(h.seq, h.type, ST_NOT_CONNECTED);
        return;
    }
    const size_t maxLen = maxMessageForMtu(li.mtu);
    if (len > maxLen) {
        drop(_c.drop_too_long);
        sendBridgeAck(h.seq, h.type, ST_BAD_LENGTH, (int32_t)maxLen);
        return;
    }
    switch (_io.sendToRobot(msg, len)) {
        case SendResult::Ok:
            _c.to_robot++;
            break;
        case SendResult::NotConnected:
            drop(_c.drop_not_connected);
            sendBridgeAck(h.seq, h.type, ST_NOT_CONNECTED);
            break;
        case SendResult::Busy:
            drop(_c.drop_busy);
            sendBridgeAck(h.seq, h.type, ST_BUSY);
            break;
        case SendResult::TooLong:
            drop(_c.drop_too_long);
            sendBridgeAck(h.seq, h.type, ST_BAD_LENGTH, (int32_t)maxLen);
            break;
    }
}

void Router::handleLocal(const MsgHeader& h, const uint8_t* msg, size_t len) {
    _c.local_commands++;
    switch (h.type) {
        case MSG_BRIDGE_GET_STATUS:
            sendStatus(h.seq, true);
            break;

        case MSG_BRIDGE_CONNECT: {
            size_t tl = 0;
            const uint8_t* t = tailData(msg, len, 0, tl);
            while (tl > 0 && t[tl - 1] == '\0') {
                tl--;  // tolerate hosts that NUL-terminate the filter
            }
            if (tl > MAX_TARGET_LEN) {
                sendBridgeAck(h.seq, h.type, ST_BAD_ARG, (int32_t)MAX_TARGET_LEN);
                break;
            }
            char filter[MAX_TARGET_LEN + 1];
            bool printable = true;
            for (size_t i = 0; i < tl; i++) {
                if (t[i] < 0x20 || t[i] > 0x7E) {
                    printable = false;
                }
                filter[i] = (char)t[i];
            }
            filter[tl] = '\0';
            if (!printable) {
                sendBridgeAck(h.seq, h.type, ST_BAD_ARG);
                break;
            }
            sendBridgeAck(h.seq, h.type, _io.requestConnect(filter));
            break;
        }

        case MSG_BRIDGE_DISCONNECT:
            sendBridgeAck(h.seq, h.type, _io.requestDisconnect());
            break;

        case MSG_BRIDGE_SCAN: {
            uint8_t st = _io.requestScan(h.seq);
            if (st != ST_OK) {
                sendScanDone(h.seq, st, 0);
            }
            // else: results + final ACK arrive later via sendScanResult/sendScanDone.
            break;
        }

        default:
            sendBridgeAck(h.seq, h.type, ST_UNKNOWN_TYPE);
            break;
    }
}

// -----------------------------------------------------------------------------
// Robot side
// -----------------------------------------------------------------------------
void Router::onRobotMessage(const uint8_t* msg, size_t len) {
    if (len < HEADER_SIZE || len > MAX_MESSAGE || !isRobotOrigin(msg[0])) {
        drop(_c.drop_bad_robot);
        return;
    }
    const uint32_t now = _io.nowMs();
    _peek.onRobotMessage(msg, len, now);
    if (writeMessage(msg, len)) {
        _c.from_robot++;
    }
    if (_observer) {
        _observer->onRobotMessage(msg, len, now);
    }
}

// -----------------------------------------------------------------------------
// Bridge-originated
// -----------------------------------------------------------------------------
SendResult Router::sendToRobotLocal(uint8_t type, const void* payload, size_t payloadLen, uint16_t* seqOut) {
    LinkInfo li;
    _io.linkInfo(li);
    if (li.state != BL_CONNECTED) {
        return SendResult::NotConnected;
    }
    const uint16_t seq = _seq.next();
    if (seqOut) {
        *seqOut = seq;
    }
    const size_t n = buildMessage(_msg, sizeof(_msg), type, 0, seq, payload, payloadLen);
    if (n == 0 || n > maxMessageForMtu(li.mtu)) {
        return SendResult::TooLong;
    }
    SendResult r = _io.sendToRobot(_msg, n);
    if (r == SendResult::Ok) {
        _c.to_robot++;
    }
    return r;
}

SendResult Router::sendAction(uint8_t action, uint16_t* seqOut) {
    ActionPayload ap;
    memset(&ap, 0, sizeof(ap));
    ap.action = action;
    ap.arg0 = ACTION_SOURCE_BRIDGE_SCREEN;
    ap.arg1 = 0.0f;
    return sendToRobotLocal(MSG_ACTION, &ap, sizeof(ap), seqOut);
}

void Router::buildStatus(BridgeStatusPayload& out) {
    LinkInfo li;
    _io.linkInfo(li);
    memset(&out, 0, sizeof(out));
    out.state = li.state;
    out.rssi = li.rssi;
    out.mtu = li.mtu;
    memcpy(out.addr, li.addr, sizeof(out.addr));
    out.protocol_version = PROTOCOL_VERSION;
    out.uptime_ms = _io.nowMs();
    out.to_robot = _c.to_robot;
    out.from_robot = _c.from_robot;
    out.dropped = _c.dropped;
    out.crc_errors = crcErrors();
    copyFixedString(out.robot_name, sizeof(out.robot_name), li.name);
}

bool Router::sendStatus(uint16_t seq, bool reply) {
    BridgeStatusPayload p;
    buildStatus(p);
    return writeBridgeMessage(MSG_BRIDGE_STATUS, reply ? HF_REPLY : 0, seq, &p, sizeof(p));
}

bool Router::sendLog(uint8_t level, const char* tag, const char* text) {
    char line[MAX_PAYLOAD - sizeof(LogPayload) + 1];
    snprintf(line, sizeof(line), "[%s] %s", tag ? tag : "Bridge", text ? text : "");
    return sendLog(level, _io.nowMs(), line);
}

bool Router::sendLog(uint8_t level, uint32_t tMs, const char* line) {
    LogPayload lp;
    lp.t_ms = tMs;
    lp.level = level;
    size_t n = line ? strlen(line) : 0;
    const size_t cap = MAX_PAYLOAD - sizeof(LogPayload);
    if (n > cap) {
        n = cap;
    }
    return writeBridgeMessage(MSG_BRIDGE_LOG, 0, _seq.next(), &lp, sizeof(lp), line, n);
}

bool Router::sendBridgeAck(uint16_t seq, uint8_t forType, uint8_t status, int32_t value, uint8_t extraFlags) {
    AckPayload a;
    memset(&a, 0, sizeof(a));
    a.for_type = forType;
    a.status = status;
    a.value = value;
    return writeBridgeMessage(MSG_BRIDGE_ACK, (uint8_t)(HF_REPLY | extraFlags), seq, &a, sizeof(a));
}

bool Router::sendScanResult(uint16_t seq, const uint8_t addr[6], int8_t rssi, const char* name) {
    BridgeScanResultPayload p;
    memcpy(p.addr, addr, sizeof(p.addr));
    p.rssi = rssi;
    size_t n = name ? strlen(name) : 0;
    if (n > 31) {
        n = 31;  // BLE legacy advertising names are <= 29 bytes anyway
    }
    return writeBridgeMessage(MSG_BRIDGE_SCAN_RESULT, HF_REPLY, seq, &p, sizeof(p), name, n);
}

bool Router::sendScanDone(uint16_t seq, uint8_t status, int32_t count) {
    return sendBridgeAck(seq, MSG_BRIDGE_SCAN, status, count, HF_LAST);
}

// -----------------------------------------------------------------------------
// Serial output
// -----------------------------------------------------------------------------
bool Router::writeBridgeMessage(uint8_t type, uint8_t flags, uint16_t seq, const void* payload, size_t payloadLen,
                                const void* tail, size_t tailLen) {
    const size_t n = buildMessage(_msg, sizeof(_msg), type, flags, seq, payload, payloadLen, tail, tailLen);
    if (n == 0) {
        return false;
    }
    return writeMessage(_msg, n);
}

bool Router::writeMessage(const uint8_t* msg, size_t len) {
    const size_t n = encodeFrame(msg, len, _frame, sizeof(_frame));
    if (n == 0) {
        drop(_c.drop_bad_robot);
        return false;
    }
    if (!_io.writeSerial(_frame, n)) {
        drop(_c.drop_serial_full);
        return false;
    }
    _c.frames_out++;
    return true;
}

}  // namespace bridge
}  // namespace jrs
