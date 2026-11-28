// Shared helpers for tests/native/bridge_*_test.cpp (not a test binary itself).
#pragma once

#include <cstring>
#include <string>
#include <vector>

#include "bridge_router.h"
#include "jrs/framing.h"
#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"

namespace bt {

using Bytes = std::vector<uint8_t>;

// Records everything the router does; behaviour is set per test.
struct FakeIo : jrs::bridge::BridgeIo {
    jrs::bridge::LinkInfo link;
    jrs::bridge::SendResult sendResult = jrs::bridge::SendResult::Ok;
    std::vector<Bytes> toRobot;
    Bytes serial;
    bool serialFull = false;
    uint32_t now = 1000;

    std::string lastFilter;
    int connects = 0;
    int disconnects = 0;
    int scans = 0;
    uint16_t scanSeq = 0;
    uint8_t connectStatus = jrs::ST_OK;
    uint8_t disconnectStatus = jrs::ST_OK;
    uint8_t scanStatus = jrs::ST_OK;

    void linkInfo(jrs::bridge::LinkInfo& out) override { out = link; }
    jrs::bridge::SendResult sendToRobot(const uint8_t* msg, size_t len) override {
        if (sendResult == jrs::bridge::SendResult::Ok) {
            toRobot.emplace_back(msg, msg + len);
        }
        return sendResult;
    }
    bool writeSerial(const uint8_t* frame, size_t len) override {
        if (serialFull) return false;
        serial.insert(serial.end(), frame, frame + len);
        return true;
    }
    uint8_t requestConnect(const char* filter) override {
        connects++;
        lastFilter = filter;
        return connectStatus;
    }
    uint8_t requestDisconnect() override {
        disconnects++;
        return disconnectStatus;
    }
    uint8_t requestScan(uint16_t seq) override {
        scans++;
        scanSeq = seq;
        return scanStatus;
    }
    uint32_t nowMs() override { return now; }

    void setConnected(uint16_t mtu = 517, const char* name = "JRS-1A2B") {
        link.state = jrs::BL_CONNECTED;
        link.mtu = mtu;
        link.rssi = -55;
        const uint8_t a[6] = {0x2B, 0x1A, 0x33, 0x44, 0x55, 0x66};
        memcpy(link.addr, a, 6);
        strncpy(link.name, name, sizeof(link.name) - 1);
    }

    // Decode every frame written to serial so far, then clear the buffer.
    std::vector<Bytes> takeFrames() {
        std::vector<Bytes> out;
        jrs::FrameDecoder dec;
        for (uint8_t b : serial) {
            const uint8_t* m;
            size_t n;
            if (dec.push(b, m, n)) out.emplace_back(m, m + n);
        }
        serial.clear();
        return out;
    }
};

inline Bytes message(uint8_t type, uint8_t flags, uint16_t seq, const void* payload = nullptr, size_t payloadLen = 0,
                     const void* tail = nullptr, size_t tailLen = 0) {
    Bytes m(jrs::MAX_MESSAGE);
    size_t n = jrs::buildMessage(m.data(), m.size(), type, flags, seq, payload, payloadLen, tail, tailLen);
    m.resize(n);
    return m;
}

inline Bytes frame(const Bytes& msg) {
    Bytes f(jrs::MAX_FRAME);
    size_t n = jrs::encodeFrame(msg.data(), msg.size(), f.data(), f.size());
    f.resize(n);
    return f;
}

inline jrs::MsgHeader header(const Bytes& m) {
    jrs::MsgHeader h{};
    jrs::parseHeader(m.data(), m.size(), h);
    return h;
}

template <typename T>
inline T payload(const Bytes& m) {
    T t{};
    jrs::readPayload(m.data(), m.size(), t);
    return t;
}

inline std::string tailText(const Bytes& m, size_t fixedLen) {
    size_t n = 0;
    const uint8_t* t = jrs::tailData(m.data(), m.size(), fixedLen, n);
    return t ? std::string((const char*)t, n) : std::string();
}

// TELEM message with `count` samples built by `fill(i, sample)`.
template <typename F>
inline Bytes telemMessage(uint8_t count, F fill, uint8_t flags = 0, uint16_t sampleSize = jrs::telemetry::SAMPLE_SIZE,
                          uint8_t type = jrs::MSG_TELEM) {
    Bytes body(sizeof(jrs::TelemHeader) + (size_t)count * sampleSize, 0);
    jrs::TelemHeader th{count, 0, sampleSize};
    memcpy(body.data(), &th, sizeof(th));
    for (uint8_t i = 0; i < count; i++) {
        jrs::telemetry::Sample s{};
        fill(i, s);
        memcpy(body.data() + sizeof(th) + (size_t)i * sampleSize, &s, sizeof(s));
    }
    return message(type, flags, 0, body.data(), body.size());
}

inline Bytes statusMessage(uint8_t mode, uint8_t lease = 0) {
    jrs::StatusPayload st{};
    st.t_ms = 1234;
    st.mode = mode;
    st.lease = lease;
    st.loop_hz = 1000;
    return message(jrs::MSG_STATUS, 0, 0, &st, sizeof(st));
}

inline Bytes ackMessage(uint16_t seq, uint8_t forType, uint8_t status) {
    jrs::AckPayload a{};
    a.for_type = forType;
    a.status = status;
    return message(jrs::MSG_ACK, jrs::HF_REPLY, seq, &a, sizeof(a));
}

}  // namespace bt
