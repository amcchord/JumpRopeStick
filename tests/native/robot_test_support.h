// Shared fakes for the robot core tests (tests/native/robot_*_test.cpp).
// Not a test itself (no _test suffix), so CMake does not build it alone.
#pragma once

#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
#include "robot_arbiter.h"
#include "robot_link.h"
#include "robot_lock.h"
#include "robot_ota.h"
#include "robot_params.h"
#include "robot_telemetry.h"

namespace rt {

using namespace jrs;
using namespace jrs::robot;

class MutexLock : public Lockable {
public:
    void lock() override { _m.lock(); }
    void unlock() override { _m.unlock(); }

private:
    std::mutex _m;
};

// Simulated transport queue: `capacity` slots; drain() empties it.
class FakeOutput : public LinkOutput {
public:
    size_t maxMsg = 512;
    size_t capacity = 64;
    uint16_t mtu = 517;
    size_t pending = 0;
    std::vector<std::vector<uint8_t>> sent;

    size_t maxMessage() const override { return maxMsg; }
    size_t freeSlots() const override { return pending >= capacity ? 0 : capacity - pending; }
    bool send(const uint8_t* msg, size_t len) override {
        if (freeSlots() == 0 || len > maxMsg) {
            return false;
        }
        sent.emplace_back(msg, msg + len);
        pending++;
        return true;
    }
    uint16_t linkMtu() const override { return mtu; }

    void drain() { pending = 0; }
    void clear() {
        sent.clear();
        pending = 0;
    }
    std::vector<std::vector<uint8_t>> ofType(uint8_t type) const {
        std::vector<std::vector<uint8_t>> r;
        for (auto& m : sent) {
            if (m.size() >= HEADER_SIZE && m[0] == type) r.push_back(m);
        }
        return r;
    }
    const std::vector<uint8_t>* last() const { return sent.empty() ? nullptr : &sent.back(); }
};

inline MsgHeader hdr(const std::vector<uint8_t>& m) {
    MsgHeader h{};
    parseHeader(m.data(), m.size(), h);
    return h;
}

template <typename T>
inline T payloadOf(const std::vector<uint8_t>& m) {
    T t{};
    readPayload(m.data(), m.size(), t);
    return t;
}

inline std::vector<uint8_t> makeMsg(uint8_t type, uint16_t seq, const void* payload = nullptr, size_t len = 0,
                                    const void* tail = nullptr, size_t tailLen = 0) {
    std::vector<uint8_t> buf(MAX_MESSAGE);
    size_t n = buildMessage(buf.data(), buf.size(), type, 0, seq, payload, len, tail, tailLen);
    buf.resize(n);
    return buf;
}

template <typename T>
inline std::vector<uint8_t> makeMsgT(uint8_t type, uint16_t seq, const T& payload) {
    return makeMsg(type, seq, &payload, sizeof(T));
}

class FakeFlash : public OtaFlash {
public:
    uint32_t maxSize = 1 << 20;
    bool failBegin = false, failWrite = false, failFinish = false;
    std::vector<uint8_t> image;
    int begins = 0, finishes = 0, aborts = 0;
    uint32_t maxImageSize() override { return maxSize; }
    bool begin(uint32_t) override {
        begins++;
        image.clear();
        return !failBegin;
    }
    bool write(const uint8_t* d, size_t n) override {
        if (failWrite) return false;
        image.insert(image.end(), d, d + n);
        return true;
    }
    bool finish() override {
        finishes++;
        return !failFinish;
    }
    void abort() override { aborts++; }
};

// Not SHA-256: a deterministic 32-byte digest, good enough to test the
// session's compare logic. Use fakeDigest() to compute the expected value.
class FakeHasher : public OtaHasher {
public:
    void start() override { _h.assign(32, 0); _n = 0; }
    void update(const uint8_t* d, size_t n) override {
        for (size_t i = 0; i < n; i++) {
            _h[_n % 32] = (uint8_t)(_h[_n % 32] * 31u + d[i] + 7u);
            _n++;
        }
    }
    void finish(uint8_t out[32]) override {
        for (int i = 0; i < 32; i++) out[i] = _h[i] ^ (uint8_t)_n;
    }
    void abort() override { aborts++; }
    int aborts = 0;

private:
    std::vector<uint8_t> _h = std::vector<uint8_t>(32, 0);
    size_t _n = 0;
};

inline std::vector<uint8_t> fakeDigest(const std::vector<uint8_t>& data) {
    FakeHasher h;
    h.start();
    h.update(data.data(), data.size());
    std::vector<uint8_t> out(32);
    h.finish(out.data());
    return out;
}

class FakeRobot : public RobotApi {
public:
    uint32_t now = 10000;
    ParamRegistry paramsReg;
    EventRing eventsRing;
    TelemetryRing telemRing;
    ControlArbiter arb;
    std::vector<EventEntry> evStore;
    std::vector<Sample> telStore;
    FakeFlash flash;
    FakeHasher hasher;
    OtaSession ota{flash, hasher};
    bool idle = true;

    int gamepadCalls = 0;
    GamepadPayload lastGamepad{};
    int armCalls = 0;
    float armL = 0, armR = 0;
    int driveCalls = 0;
    float driveL = 0, driveR = 0;
    std::vector<uint8_t> actions;
    uint8_t actionResult = ST_OK;
    std::vector<uint8_t> storeOps;
    uint8_t storeResult = ST_OK;
    bool rebootRequested = false;
    uint32_t rebootDelay = 0;
    bool logForwarding = false;
    std::deque<std::string> logs;

    explicit FakeRobot(uint32_t telCap = 200, uint32_t evCap = 64) : evStore(evCap), telStore(telCap) {
        eventsRing.init(evStore.data(), evCap);
        telemRing.init(telStore.data(), telCap);
        arb.setEventRing(&eventsRing);
        ota.setEventRing(&eventsRing);
    }

    void pushSamples(uint32_t n) {
        for (uint32_t i = 0; i < n; i++) {
            Sample s{};
            s.t_ms = now;
            s.pitch_rad = -1.0f;
            s.drive_l = (float)(telemRing.newestSeq() + 1);  // payload marker == seq
            telemRing.push(s);
            now += 10;
        }
    }

    uint32_t nowMs() override { return now; }
    ParamRegistry& params() override { return paramsReg; }
    EventRing& events() override { return eventsRing; }
    TelemetryRing& telemetry() override { return telemRing; }
    ControlArbiter& arbiter() override { return arb; }

    void fillInfo(InfoPayload& info) override {
        info.protocol_version = PROTOCOL_VERSION;
        info.sample_size = (uint16_t)telemetry::SAMPLE_SIZE;
        info.schema_hash = telemetry::SCHEMA_HASH;
        info.sample_rate_hz = (uint16_t)telemetry::SAMPLE_RATE_HZ;
        info.param_count = ParamRegistry::count();
        info.ring_capacity = telemRing.capacity();
        info.ring_oldest_seq = telemRing.oldestSeq();
        info.ring_newest_seq = telemRing.newestSeq();
        info.uptime_ms = now;
        copyFixedString(info.fw_version, sizeof(info.fw_version), "test-fw");
        copyFixedString(info.name, sizeof(info.name), "JRS-TEST");
    }
    void fillStatus(StatusPayload& st) override {
        st.t_ms = now;
        st.mode = 0;
        st.lease = arb.leaseHeld() ? 1 : 0;
    }
    bool otaActive() override { return ota.active(); }
    bool motionIdle() override { return idle; }
    bool rebootPending() override { return rebootRequested; }

    void setVirtualGamepad(const GamepadPayload& g) override {
        gamepadCalls++;
        lastGamepad = g;
    }
    void setArmTarget(float l, float r) override {
        armCalls++;
        armL = l;
        armR = r;
    }
    void setDrive(float l, float r) override {
        driveCalls++;
        driveL = l;
        driveR = r;
    }
    uint8_t action(uint8_t a, float, float) override {
        actions.push_back(a);
        return actionResult;
    }
    uint8_t paramStore(uint8_t op) override {
        storeOps.push_back(op);
        return storeResult;
    }
    void requestReboot(uint32_t delayMs) override {
        rebootRequested = true;
        rebootDelay = delayMs;
    }
    uint8_t otaBegin(uint32_t size, const uint8_t sha[32]) override {
        return ota.begin(size, sha, OTA_SRC_LINK, idle, now);
    }
    uint8_t otaData(uint32_t offset, const uint8_t* d, size_t len, uint32_t* received) override {
        uint8_t st = ota.data(offset, d, len, now);
        *received = ota.received();
        return st;
    }
    uint8_t otaEnd() override { return ota.end(now); }
    void otaAbort() override { ota.abort(ST_FAILED, now); }

    void setLogForwarding(bool e) override { logForwarding = e; }
    bool popLog(LogPayload& h, char* text, size_t cap, size_t* len) override {
        if (logs.empty()) return false;
        std::string s = logs.front();
        logs.pop_front();
        h.t_ms = now;
        h.level = LL_INFO;
        size_t n = s.size() < cap ? s.size() : cap;
        memcpy(text, s.data(), n);
        *len = n;
        return true;
    }
};

}  // namespace rt
