// Tests for the link dispatcher (main/core/robot_link.*) against a fake robot.
#include <cmath>
#include <string>
#include <vector>

#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
#include "minitest.h"
#include "robot_link.h"
#include "robot_test_support.h"

using namespace jrs;
using namespace jrs::robot;
using rt::hdr;
using rt::makeMsg;
using rt::makeMsgT;
using rt::payloadOf;

namespace {

struct Fx {
    rt::FakeRobot robot;
    rt::FakeOutput out;
    LinkSession s{robot, out, SRC_BLE, true};
    Fx() { s.reset(); }
    void send(const std::vector<uint8_t>& m) { s.handle(m.data(), m.size()); }
    AckPayload lastAck() {
        auto acks = out.ofType(MSG_ACK);
        return acks.empty() ? AckPayload{} : payloadOf<AckPayload>(acks.back());
    }
    size_t count(uint8_t type) const { return out.ofType(type).size(); }
    void action(uint8_t a, float arg0 = 0, float arg1 = 0, uint16_t seq = 1) {
        ActionPayload p{};
        p.action = a;
        p.arg0 = arg0;
        p.arg1 = arg1;
        send(makeMsgT(MSG_ACTION, seq, p));
    }
    std::vector<Sample> samplesOf(const std::vector<uint8_t>& m) {
        TelemHeader th;
        memcpy(&th, m.data() + HEADER_SIZE, sizeof(th));
        std::vector<Sample> v(th.count);
        for (size_t i = 0; i < th.count; i++)
            memcpy(&v[i], m.data() + HEADER_SIZE + sizeof(th) + i * telemetry::SAMPLE_SIZE, telemetry::SAMPLE_SIZE);
        return v;
    }
};

}  // namespace

// ---------------------------------------------------------------------------
// Basic request/reply
// ---------------------------------------------------------------------------

TEST(link_ping_info_and_unknown) {
    Fx f;
    PingPayload p{0xABCD1234};
    f.send(makeMsgT(MSG_PING, 77, p));
    auto pong = f.out.ofType(MSG_PONG);
    CHECK_EQ(pong.size(), (size_t)1);
    CHECK_EQ(hdr(pong[0]).seq, 77);
    CHECK_EQ(hdr(pong[0]).flags & HF_REPLY, HF_REPLY);
    CHECK_EQ(payloadOf<PongPayload>(pong[0]).host_ms, 0xABCD1234u);
    CHECK_EQ(payloadOf<PongPayload>(pong[0]).robot_ms, f.robot.now);

    f.send(makeMsg(MSG_GET_INFO, 78));
    auto info = f.out.ofType(MSG_INFO);
    CHECK_EQ(info.size(), (size_t)1);
    InfoPayload ip = payloadOf<InfoPayload>(info[0]);
    CHECK_EQ(ip.schema_hash, telemetry::SCHEMA_HASH);
    CHECK_EQ(ip.link_mtu, 517);
    CHECK_EQ(ip.param_count, ParamRegistry::count());

    f.send(makeMsg(0x30, 79));  // unused host->robot code
    CHECK_EQ(f.lastAck().status, ST_UNKNOWN_TYPE);
    CHECK_EQ(f.lastAck().for_type, 0x30);
    size_t before = f.out.sent.size();
    f.send(makeMsg(MSG_PONG, 80));  // robot-origin types are ignored
    uint8_t shortMsg[2] = {MSG_PING, 0};
    f.s.handle(shortMsg, 2);
    CHECK_EQ(f.out.sent.size(), before);

    f.send(makeMsg(MSG_PING, 81));  // missing payload
    CHECK_EQ(f.lastAck().status, ST_BAD_LENGTH);
    CHECK_EQ(hdr(*f.out.last()).seq, 81);
}

TEST(link_replies_dropped_when_output_full) {
    Fx f;
    f.out.capacity = 1;
    f.send(makeMsg(MSG_GET_INFO, 1));
    f.send(makeMsg(MSG_GET_INFO, 2));  // no slot: dropped, never blocks
    CHECK_EQ(f.count(MSG_INFO), (size_t)1);
}

// ---------------------------------------------------------------------------
// Lease, motion, e-stop
// ---------------------------------------------------------------------------

TEST(link_motion_takes_and_refreshes_lease) {
    Fx f;
    f.send(makeMsg(MSG_HEARTBEAT, 1));
    CHECK(f.robot.arb.leaseHeld());
    CHECK_EQ(f.robot.arb.owner(), SRC_BLE);
    CHECK_EQ(f.out.sent.size(), (size_t)0);  // HEARTBEAT has no reply on success

    GamepadPayload g{};
    g.lx = 100;
    g.buttons = 0x04;
    f.robot.now += 400;
    f.send(makeMsgT(MSG_GAMEPAD, 2, g));
    CHECK_EQ(f.robot.gamepadCalls, 1);
    CHECK_EQ(f.robot.lastGamepad.lx, 100);
    CHECK_EQ(f.robot.arb.lastRefreshMs(), f.robot.now);

    f.robot.arb.tick(f.robot.now + 500, 500);
    CHECK(f.robot.arb.leaseHeld());
    f.robot.arb.tick(f.robot.now + 501, 500);
    CHECK(!f.robot.arb.leaseHeld());
    CHECK(f.robot.arb.consumeInputLost());
}

TEST(link_second_transport_is_busy) {
    Fx f;
    rt::FakeOutput wifiOut;
    LinkSession wifi(f.robot, wifiOut, SRC_WIFI, false);
    wifi.reset();
    f.send(makeMsg(MSG_HEARTBEAT, 1));
    auto hb = makeMsg(MSG_HEARTBEAT, 9);
    wifi.handle(hb.data(), hb.size());
    auto acks = wifiOut.ofType(MSG_ACK);
    CHECK_EQ(acks.size(), (size_t)1);
    CHECK_EQ(payloadOf<AckPayload>(acks[0]).status, ST_BUSY);
    CHECK_EQ(payloadOf<AckPayload>(acks[0]).for_type, MSG_HEARTBEAT);
}

TEST(link_arm_target_range_is_acked) {
    Fx f;
    ArmTargetPayload a{6.6f, 0.0f};  // default link.arm_limit_rad = 6.5
    f.send(makeMsgT(MSG_ARM_TARGET, 1, a));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    CHECK_EQ(f.lastAck().for_type, MSG_ARM_TARGET);
    CHECK_EQ(hdr(*f.out.last()).seq, 1);
    a = {0.0f, -6.6f};
    f.send(makeMsgT(MSG_ARM_TARGET, 2, a));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    CHECK_EQ(f.robot.armCalls, 0);
    a = {6.4f, -6.4f};
    size_t before = f.out.sent.size();
    f.send(makeMsgT(MSG_ARM_TARGET, 3, a));
    CHECK_EQ(f.robot.armCalls, 1);
    CHECK_EQ(f.out.sent.size(), before);  // accepted: no reply
    f.robot.paramsReg.set(P_LINK_ARM_LIMIT, 3.0f);
    a = {-3.5f, 0.0f};
    f.send(makeMsgT(MSG_ARM_TARGET, 4, a));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    CHECK_EQ(f.robot.armCalls, 1);
}

TEST(link_arm_target_and_drive_validation) {
    Fx f;
    ArmTargetPayload a{NAN, 0.0f};
    f.send(makeMsgT(MSG_ARM_TARGET, 1, a));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    CHECK_EQ(f.robot.armCalls, 0);
    CHECK(!f.robot.arb.leaseHeld());  // invalid commands do not take the lease
    a = {-1.79f, -1.79f};
    f.send(makeMsgT(MSG_ARM_TARGET, 2, a));
    CHECK_EQ(f.robot.armCalls, 1);
    CHECK_EQ(f.robot.armL, -1.79f);

    DrivePayload d{2.0f, -3.0f};
    f.send(makeMsgT(MSG_DRIVE, 3, d));
    CHECK_EQ(f.robot.driveCalls, 1);
    CHECK_EQ(f.robot.driveL, 1.0f);
    CHECK_EQ(f.robot.driveR, -1.0f);
    d = {INFINITY, 0};
    f.send(makeMsgT(MSG_DRIVE, 4, d));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    CHECK_EQ(f.robot.driveCalls, 1);
}

TEST(link_estop_blocks_motion_until_cleared) {
    Fx f;
    f.send(makeMsg(MSG_HEARTBEAT, 1));
    f.action(ACT_ESTOP, 1.0f, 0, 2);
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK(f.robot.arb.estopped());
    CHECK(!f.robot.arb.leaseHeld());

    f.send(makeMsg(MSG_HEARTBEAT, 3));
    CHECK_EQ(f.lastAck().status, ST_ESTOPPED);
    CHECK_EQ(f.lastAck().for_type, MSG_HEARTBEAT);
    GamepadPayload g{};
    f.send(makeMsgT(MSG_GAMEPAD, 4, g));
    CHECK_EQ(f.lastAck().status, ST_ESTOPPED);
    CHECK_EQ(f.robot.gamepadCalls, 0);
    ArmTargetPayload a{0, 0};
    f.send(makeMsgT(MSG_ARM_TARGET, 5, a));
    CHECK_EQ(f.robot.armCalls, 0);
    DrivePayload d{0.5f, 0.5f};
    f.send(makeMsgT(MSG_DRIVE, 6, d));
    CHECK_EQ(f.robot.driveCalls, 0);
    f.action(ACT_BALANCE_START, 0, 0, 7);
    CHECK_EQ(f.lastAck().status, ST_ESTOPPED);
    CHECK(f.robot.actions.empty());

    // safety actions still work while e-stopped
    f.action(ACT_MOTORS_OFF, 0, 0, 8);
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK_EQ(f.robot.actions.size(), (size_t)1);

    f.action(ACT_CLEAR_ESTOP, 0, 0, 9);
    CHECK(!f.robot.arb.estopped());
    f.send(makeMsg(MSG_HEARTBEAT, 10));
    CHECK(f.robot.arb.leaseHeld());

    // EV_ESTOP source comes from arg0
    EventEntry e[16];
    size_t n = f.robot.eventsRing.copySince(0, e, 16);
    bool found = false;
    for (size_t i = 0; i < n; i++)
        if (e[i].ev.code == telemetry::EV_ESTOP) {
            found = true;
            CHECK_EQ(e[i].ev.a, 1.0f);
        }
    CHECK(found);
}

TEST(link_estop_source_and_idempotent_repeats) {
    auto estopEvents = [](rt::FakeRobot& r) {
        std::vector<EventEntry> out;
        EventEntry e[64];
        size_t n = r.eventsRing.copySince(0, e, 64);
        for (size_t i = 0; i < n; i++)
            if (e[i].ev.code == telemetry::EV_ESTOP) out.push_back(e[i]);
        return out;
    };
    {
        Fx f;  // plain link e-stop
        f.action(ACT_ESTOP, 0.0f, 0, 5);
        CHECK_EQ(hdr(*f.out.last()).seq, 5);
        auto ev = estopEvents(f.robot);
        CHECK_EQ(ev.size(), (size_t)1);
        CHECK_EQ(ev[0].ev.a, 0.0f);
    }
    {
        Fx f;  // bridge screen: seq in the bridge range, resent every 250 ms
        for (int i = 0; i < 4; i++) {
            f.action(ACT_ESTOP, 1.0f, 0, (uint16_t)(0xFF10 + i));
            CHECK_EQ(f.lastAck().status, ST_OK);
            CHECK_EQ(f.lastAck().for_type, MSG_ACTION);
            CHECK_EQ(hdr(*f.out.last()).seq, 0xFF10 + i);  // every repeat is ACKed
        }
        auto ev = estopEvents(f.robot);
        CHECK_EQ(ev.size(), (size_t)1);  // one EV_ESTOP per latch
        CHECK_EQ(ev[0].ev.a, 1.0f);
        EventEntry all[64];
        size_t n = f.robot.eventsRing.copySince(0, all, 64);
        int actions = 0;
        for (size_t i = 0; i < n; i++)
            if (all[i].ev.code == telemetry::EV_ACTION) actions++;
        CHECK_EQ(actions, 1);  // repeats are ACKed but not re-recorded
        f.action(ACT_CLEAR_ESTOP, 1.0f, 0, 0xFF20);
        CHECK_EQ(f.lastAck().status, ST_OK);
        CHECK_EQ(hdr(*f.out.last()).seq, 0xFF20);
        CHECK(!f.robot.arb.estopped());
    }
    {
        Fx f;  // bridge seq range alone marks the bridge as source
        f.action(ACT_ESTOP, 0.0f, 0, 0xFF00);
        CHECK_EQ(estopEvents(f.robot)[0].ev.a, 1.0f);
        Fx g;  // other arg0 values -> link
        g.action(ACT_ESTOP, 2.0f, 0, 7);
        CHECK_EQ(estopEvents(g.robot)[0].ev.a, 0.0f);
    }
}

TEST(link_estopped_acks_rate_limited) {
    Fx f;
    f.action(ACT_ESTOP, 0, 0, 1);
    f.out.clear();
    for (uint16_t i = 0; i < 25; i++) f.send(makeMsg(MSG_HEARTBEAT, (uint16_t)(100 + i)));
    auto acks = f.out.ofType(MSG_ACK);
    CHECK_EQ(acks.size(), (size_t)LinkSession::MAX_ESTOP_ACKS_PER_S);
    CHECK_EQ(hdr(acks[0]).seq, 100);
    CHECK_EQ(payloadOf<AckPayload>(acks[0]).status, ST_ESTOPPED);
    // actions are always answered
    f.action(ACT_BALANCE_START, 0, 0, 200);
    CHECK_EQ(f.lastAck().status, ST_ESTOPPED);
    CHECK_EQ(hdr(*f.out.last()).seq, 200);
    // next second: answered again
    f.robot.now += 1000;
    f.out.clear();
    f.send(makeMsg(MSG_HEARTBEAT, 300));
    CHECK_EQ(f.lastAck().status, ST_ESTOPPED);
    CHECK_EQ(hdr(*f.out.last()).seq, 300);
}

TEST(link_actions_map_to_robot_and_record_events) {
    Fx f;
    f.action(ACT_BALANCE_START, 0, 0, 1);
    CHECK_EQ(f.robot.actions.size(), (size_t)1);
    CHECK_EQ(f.robot.actions[0], ACT_BALANCE_START);
    CHECK(f.robot.arb.leaseHeld());  // motion action takes the lease
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK_EQ(f.lastAck().value, ACT_BALANCE_START);

    f.robot.actionResult = ST_NOT_ALLOWED;
    f.action(ACT_BALANCE_STOP, 0, 0, 2);
    CHECK_EQ(f.lastAck().status, ST_NOT_ALLOWED);
    f.robot.actionResult = ST_OK;

    for (uint8_t a : {ACT_SELF_RIGHT, ACT_ARMS_HOME, ACT_SET_ZERO}) f.action(a, 0, 0, 3);
    CHECK_EQ(f.robot.actions.size(), (size_t)5);

    f.action(ACT_BALANCE_ARM_OFFSET, 0.1f, -0.2f, 4);
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK_NEAR(f.robot.paramsReg.get(P_ND_OFFSET_L), 0.1, 1e-6);
    CHECK_NEAR(f.robot.paramsReg.get(P_ND_OFFSET_R), -0.2, 1e-6);

    f.action(ACT_WIFI_ENABLE, 0.0f, 0, 5);
    CHECK_EQ(f.robot.paramsReg.getInt(P_WIFI_ENABLED), 0L);
    f.action(ACT_WIFI_ENABLE, 1.0f, 0, 6);
    CHECK_EQ(f.robot.paramsReg.getInt(P_WIFI_ENABLED), 1L);

    f.action(99, 0, 0, 7);
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);

    ActionPayload shortA{};
    f.send(makeMsg(MSG_ACTION, 8, &shortA, 4));
    CHECK_EQ(f.lastAck().status, ST_BAD_LENGTH);

    // RELEASE drops the lease and fires the disconnect pulse
    f.robot.arb.consumeInputLost();
    f.action(ACT_RELEASE, 0, 0, 9);
    CHECK(!f.robot.arb.leaseHeld());
    CHECK(f.robot.arb.consumeInputLost());

    // successful actions are recorded as EV_ACTION
    EventEntry e[64];
    size_t n = f.robot.eventsRing.copySince(0, e, 64);
    int actionEvents = 0;
    for (size_t i = 0; i < n; i++)
        if (e[i].ev.code == telemetry::EV_ACTION) actionEvents++;
    CHECK_EQ(actionEvents, 8);  // START, SELF_RIGHT, ARMS_HOME, SET_ZERO, OFFSET, WIFI x2, RELEASE
}

TEST(link_motion_refused_during_ota_and_human_holdoff) {
    Fx f;
    uint8_t sha[32] = {};
    CHECK_EQ(f.robot.ota.begin(10, sha, OTA_SRC_WIFI, true, f.robot.now), ST_OK);
    f.send(makeMsg(MSG_HEARTBEAT, 1));
    CHECK_EQ(f.lastAck().status, ST_BUSY);
    f.robot.ota.abort(ST_FAILED, f.robot.now);

    f.robot.arb.humanInput(f.robot.now, true, true);
    f.send(makeMsg(MSG_HEARTBEAT, 2));
    CHECK_EQ(f.lastAck().status, ST_NOT_ALLOWED);
    f.robot.now += 2001;
    f.send(makeMsg(MSG_HEARTBEAT, 3));
    CHECK(f.robot.arb.leaseHeld());
}

// ---------------------------------------------------------------------------
// Params
// ---------------------------------------------------------------------------

TEST(link_param_get_set) {
    Fx f;
    ParamGetPayload g{P_ND_KP};
    f.send(makeMsgT(MSG_PARAM_GET, 5, g));
    auto pv = f.out.ofType(MSG_PARAM_VALUE);
    CHECK_EQ(pv.size(), (size_t)1);
    ParamValuePayload v = payloadOf<ParamValuePayload>(pv[0]);
    CHECK_EQ(v.id, P_ND_KP);
    CHECK_EQ(v.count, ParamRegistry::count());
    CHECK(strncmp(v.name, "nd.kp", sizeof(v.name)) == 0);
    CHECK_EQ(v.value, f.robot.paramsReg.getDefault(P_ND_KP));

    g.id = 999;
    f.send(makeMsgT(MSG_PARAM_GET, 6, g));
    CHECK_EQ(f.lastAck().status, ST_UNKNOWN_PARAM);
    CHECK_EQ(f.lastAck().value, 999);

    ParamSetPayload s{};
    s.id = P_ND_KP;
    s.value = 100.0f;  // clamped to max
    f.send(makeMsgT(MSG_PARAM_SET, 7, s));
    pv = f.out.ofType(MSG_PARAM_VALUE);
    v = payloadOf<ParamValuePayload>(pv.back());
    CHECK_EQ(hdr(pv.back()).seq, 7);
    CHECK_EQ(v.value, v.max);
    CHECK_EQ(f.robot.paramsReg.get(P_ND_KP), v.max);

    EventEntry e[8];
    size_t n = f.robot.eventsRing.copySince(0, e, 8);
    CHECK_EQ(n, (size_t)1);
    CHECK_EQ(e[0].ev.code, (uint16_t)telemetry::EV_PARAM_SET);
    CHECK_EQ(e[0].ev.a, (float)P_ND_KP);
    CHECK(std::string(e[0].text, e[0].textLen) == "nd.kp");

    s.value = NAN;
    f.send(makeMsgT(MSG_PARAM_SET, 8, s));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    s.id = 0;
    s.value = 1;
    f.send(makeMsgT(MSG_PARAM_SET, 9, s));
    CHECK_EQ(f.lastAck().status, ST_UNKNOWN_PARAM);
}

TEST(link_param_list_paced_with_hf_last) {
    Fx f;
    f.out.capacity = 6;  // forces pacing across several pumps
    ParamGetPayload g{0};
    f.send(makeMsgT(MSG_PARAM_LIST, 42, g));
    CHECK(f.s.jobsPending());
    for (int i = 0; i < 100 && f.s.jobsPending(); i++) {
        f.out.drain();
        f.s.pumpJobs();
    }
    CHECK(!f.s.jobsPending());
    auto pv = f.out.ofType(MSG_PARAM_VALUE);
    CHECK_EQ(pv.size(), (size_t)ParamRegistry::count());
    for (size_t i = 0; i < pv.size(); i++) {
        CHECK_EQ(hdr(pv[i]).seq, 42);
        CHECK_EQ(payloadOf<ParamValuePayload>(pv[i]).id, (uint16_t)(i + 1));
        bool last = (hdr(pv[i]).flags & HF_LAST) != 0;
        CHECK_EQ(last, i + 1 == pv.size());
    }

    f.out.clear();
    f.out.capacity = 64;
    g.id = 30;
    f.send(makeMsgT(MSG_PARAM_LIST, 43, g));
    for (int i = 0; i < 10; i++) f.s.pumpJobs();
    pv = f.out.ofType(MSG_PARAM_VALUE);
    CHECK_EQ(pv.size(), (size_t)(ParamRegistry::count() - 29));
    CHECK((hdr(pv.back()).flags & HF_LAST) != 0);

    g.id = ParamRegistry::count() + 1;
    f.send(makeMsgT(MSG_PARAM_LIST, 44, g));
    CHECK_EQ(f.lastAck().status, ST_UNKNOWN_PARAM);
}

TEST(link_param_store_ops) {
    Fx f;
    ParamStorePayload p{PSTORE_SAVE};
    f.send(makeMsgT(MSG_PARAM_STORE, 1, p));
    CHECK_EQ(f.robot.storeOps.size(), (size_t)1);
    CHECK_EQ(f.lastAck().status, ST_OK);
    f.robot.storeResult = ST_NOT_ALLOWED;
    p.op = PSTORE_DEFAULTS;
    f.send(makeMsgT(MSG_PARAM_STORE, 2, p));
    CHECK_EQ(f.lastAck().status, ST_NOT_ALLOWED);
    p.op = 7;
    f.send(makeMsgT(MSG_PARAM_STORE, 3, p));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    CHECK_EQ(f.robot.storeOps.size(), (size_t)2);
}

// ---------------------------------------------------------------------------
// Mark, schema, reboot, events
// ---------------------------------------------------------------------------

TEST(link_mark_records_event_with_text) {
    Fx f;
    MarkPayload m{7};
    std::string text(80, 'q');
    f.send(makeMsg(MSG_MARK, 3, &m, sizeof(m), text.data(), text.size()));
    CHECK_EQ(f.lastAck().status, ST_OK);
    EventEntry e[4];
    CHECK_EQ(f.robot.eventsRing.copySince(0, e, 4), (size_t)1);
    CHECK_EQ(e[0].ev.code, (uint16_t)telemetry::EV_MARK);
    CHECK_EQ(e[0].ev.a, 7.0f);
    CHECK_EQ(e[0].textLen, (uint8_t)EVENT_TEXT_MAX);
    CHECK_EQ(f.lastAck().value, (int32_t)e[0].ev.index);
}

static std::string fetchSchema(Fx& f, size_t* chunks) {
    std::string got;
    uint32_t offset = 0;
    *chunks = 0;
    for (int guard = 0; guard < 200; guard++) {
        SchemaGetPayload p{offset};
        f.out.clear();
        f.send(makeMsgT(MSG_SCHEMA_GET, (uint16_t)guard, p));
        auto c = f.out.ofType(MSG_SCHEMA_CHUNK);
        if (c.size() != 1) break;
        SchemaChunkHeader ch;
        memcpy(&ch, c[0].data() + HEADER_SIZE, sizeof(ch));
        if (ch.offset != offset || ch.total != telemetry::SCHEMA_JSON_LEN) break;
        size_t n = c[0].size() - HEADER_SIZE - sizeof(ch);
        got.append((const char*)c[0].data() + HEADER_SIZE + sizeof(ch), n);
        offset += (uint32_t)n;
        (*chunks)++;
        if (hdr(c[0]).flags & HF_LAST) break;
    }
    return got;
}

TEST(link_schema_get_chunks_reassemble) {
    Fx f;
    size_t chunks = 0;
    std::string s = fetchSchema(f, &chunks);
    CHECK(s == std::string(telemetry::SCHEMA_JSON, telemetry::SCHEMA_JSON_LEN));
    CHECK_EQ(chunks, (telemetry::SCHEMA_JSON_LEN + 499) / 500);  // 512 - 4 - 8 = 500 bytes per chunk

    Fx g;
    g.out.maxMsg = 157;  // ATT MTU 160
    s = fetchSchema(g, &chunks);
    CHECK(s == std::string(telemetry::SCHEMA_JSON, telemetry::SCHEMA_JSON_LEN));
    CHECK_EQ(chunks, (telemetry::SCHEMA_JSON_LEN + 144) / 145);

    SchemaGetPayload p{(uint32_t)telemetry::SCHEMA_JSON_LEN + 1};
    f.send(makeMsgT(MSG_SCHEMA_GET, 1, p));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
}

TEST(link_estop_and_clear_in_one_poll_still_latches) {
    Fx f;
    // one /api/link body: ESTOP followed by CLEAR before the loop runs
    f.action(ACT_ESTOP, 0, 0, 1);
    f.action(ACT_CLEAR_ESTOP, 0, 0, 2);
    CHECK(!f.robot.arb.estopped());
    CHECK(f.robot.arb.consumeEstopLatched());
}

TEST(link_reboot_refused_unless_motion_idle_and_not_estopped) {
    Fx f;
    RebootPayload p{REBOOT_MAGIC};
    f.robot.idle = false;  // e.g. wheels turning or balance running
    f.send(makeMsgT(MSG_REBOOT, 1, p));
    CHECK_EQ(f.lastAck().status, ST_NOT_ALLOWED);
    CHECK(!f.robot.rebootRequested);
    f.robot.idle = true;
    f.action(ACT_ESTOP, 0, 0, 2);
    f.send(makeMsgT(MSG_REBOOT, 3, p));
    CHECK_EQ(f.lastAck().status, ST_ESTOPPED);  // a reboot must not clear the latch
    CHECK(!f.robot.rebootRequested);
    f.action(ACT_CLEAR_ESTOP, 0, 0, 4);
    uint8_t sha[32] = {};
    CHECK_EQ(f.robot.ota.begin(10, sha, OTA_SRC_WIFI, true, f.robot.now), ST_OK);
    f.send(makeMsgT(MSG_REBOOT, 5, p));
    CHECK_EQ(f.lastAck().status, ST_BUSY);  // OTA in progress
    f.robot.ota.abort(ST_FAILED, f.robot.now);
    f.send(makeMsgT(MSG_REBOOT, 6, p));
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK(f.robot.rebootRequested);
}

TEST(link_ota_begin_refused_unless_motion_idle_or_reboot_pending) {
    Fx f;
    OtaBeginPayload b{};
    b.size = 100;
    f.robot.idle = false;
    f.send(makeMsgT(MSG_OTA_BEGIN, 1, b));
    CHECK_EQ(f.lastAck().status, ST_NOT_ALLOWED);
    CHECK(!f.robot.ota.active());
    f.robot.idle = true;
    f.robot.rebootRequested = true;  // post-OTA reboot scheduled
    f.send(makeMsgT(MSG_OTA_BEGIN, 2, b));
    CHECK_EQ(f.lastAck().status, ST_BUSY);
    f.robot.rebootRequested = false;
    // allowed while e-stopped (motors are stopped)
    f.action(ACT_ESTOP, 0, 0, 3);
    f.send(makeMsgT(MSG_OTA_BEGIN, 4, b));
    CHECK_EQ(f.lastAck().status, ST_OK);
}

TEST(link_reboot_requires_magic) {
    Fx f;
    RebootPayload p{0x12345678};
    f.send(makeMsgT(MSG_REBOOT, 1, p));
    CHECK_EQ(f.lastAck().status, ST_BAD_ARG);
    CHECK(!f.robot.rebootRequested);
    p.magic = REBOOT_MAGIC;
    f.send(makeMsgT(MSG_REBOOT, 2, p));
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK(f.robot.rebootRequested);
    CHECK_EQ(f.robot.rebootDelay, 500u);
}

TEST(link_events_get_replays_then_acks) {
    Fx f;
    for (int i = 0; i < 5; i++) f.robot.eventsRing.record(telemetry::EV_MARK, (float)i, 0, 100 + i, "m");
    EventsGetPayload p{2};
    f.send(makeMsgT(MSG_EVENTS_GET, 9, p));
    for (int i = 0; i < 5; i++) f.s.pumpJobs();
    auto evs = f.out.ofType(MSG_EVENT);
    CHECK_EQ(evs.size(), (size_t)3);
    CHECK_EQ(payloadOf<EventPayload>(evs[0]).index, 3u);
    CHECK_EQ(hdr(evs[0]).flags & HF_REPLY, HF_REPLY);
    CHECK_EQ(hdr(evs[0]).seq, 9);
    CHECK_EQ(evs[0].size(), HEADER_SIZE + sizeof(EventPayload) + 1);  // tail text "m"
    AckPayload a = f.lastAck();
    CHECK_EQ(a.for_type, MSG_EVENTS_GET);
    CHECK_EQ(a.value, 3);
    CHECK((hdr(*f.out.last()).flags & HF_LAST) != 0);
}

// ---------------------------------------------------------------------------
// Streams
// ---------------------------------------------------------------------------

TEST(link_status_and_live_events_while_connected) {
    Fx f;
    f.s.pump();
    CHECK_EQ(f.count(MSG_STATUS), (size_t)1);
    f.s.pump();
    CHECK_EQ(f.count(MSG_STATUS), (size_t)1);  // 1 Hz
    f.robot.now += 1000;
    f.s.pump();
    CHECK_EQ(f.count(MSG_STATUS), (size_t)2);

    f.robot.eventsRing.record(telemetry::EV_GAMEPAD_CONNECT, 0, 0, f.robot.now);
    f.s.pump();
    auto evs = f.out.ofType(MSG_EVENT);
    CHECK_EQ(evs.size(), (size_t)1);
    CHECK_EQ(hdr(evs[0]).flags & HF_REPLY, 0);
    CHECK_EQ(payloadOf<EventPayload>(evs[0]).code, (uint16_t)telemetry::EV_GAMEPAD_CONNECT);
    f.s.pump();
    CHECK_EQ(f.count(MSG_EVENT), (size_t)1);

    // events recorded before the session started are not streamed live
    rt::FakeRobot r2;
    r2.eventsRing.record(telemetry::EV_BOOT, 0, 0, 0);
    rt::FakeOutput o2;
    LinkSession s2(r2, o2, SRC_BLE, true);
    s2.reset();
    s2.pump();
    CHECK_EQ(o2.ofType(MSG_EVENT).size(), (size_t)0);

    // the WiFi session never streams
    rt::FakeOutput o3;
    LinkSession s3(f.robot, o3, SRC_WIFI, false);
    s3.reset();
    f.robot.eventsRing.record(telemetry::EV_MARK, 0, 0, 0);
    s3.pump();
    CHECK_EQ(o3.sent.size(), (size_t)0);
    StreamConfigPayload sc{1, 1, 0, 0};
    auto m = makeMsgT(MSG_STREAM_CONFIG, 1, sc);
    s3.handle(m.data(), m.size());
    CHECK_EQ(payloadOf<AckPayload>(o3.sent.back()).status, ST_NOT_ALLOWED);
}

TEST(link_telem_packs_to_mtu_and_divider) {
    Fx f;
    f.s.pump();  // initial STATUS
    StreamConfigPayload sc{1, 1, 0, 0};
    f.send(makeMsgT(MSG_STREAM_CONFIG, 1, sc));
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK_EQ(f.lastAck().value, 1);
    CHECK_EQ(f.s.samplesPerMessage(), (size_t)3);
    f.robot.pushSamples(9);
    f.s.pump();
    auto t = f.out.ofType(MSG_TELEM);
    CHECK_EQ(t.size(), (size_t)3);
    uint32_t expect = 1;
    for (auto& m : t) {
        CHECK(m.size() <= f.out.maxMsg);
        auto ss = f.samplesOf(m);
        CHECK_EQ(ss.size(), (size_t)3);
        for (auto& s : ss) {
            CHECK_EQ(s.seq, expect);
            CHECK_EQ(s.drive_l, (float)expect);
            expect++;
        }
    }
    CHECK_EQ(f.s.telemSent(), 9u);

    // divider 0 -> telem.divider param (2): only even seqs
    f.out.clear();
    sc.divider = 0;
    f.send(makeMsgT(MSG_STREAM_CONFIG, 2, sc));
    CHECK_EQ(f.lastAck().value, 2);
    f.robot.pushSamples(12);  // seq 10..21
    f.s.pump();
    t = f.out.ofType(MSG_TELEM);
    std::vector<uint32_t> seqs;
    for (auto& m : t)
        for (auto& s : f.samplesOf(m)) seqs.push_back(s.seq);
    CHECK_EQ(seqs.size(), (size_t)6);
    for (size_t i = 0; i < seqs.size(); i++) CHECK_EQ(seqs[i], (uint32_t)(10 + 2 * i));

    // disable
    sc.enable = 0;
    f.send(makeMsgT(MSG_STREAM_CONFIG, 3, sc));
    f.out.clear();
    f.robot.pushSamples(10);
    f.s.pump();
    CHECK_EQ(f.count(MSG_TELEM), (size_t)0);
}

TEST(link_telem_latency_flush_and_small_mtu) {
    Fx f;
    f.s.pump();
    StreamConfigPayload sc{1, 1, 0, 0};
    f.send(makeMsgT(MSG_STREAM_CONFIG, 1, sc));
    f.robot.pushSamples(1);
    f.s.pump();
    CHECK_EQ(f.count(MSG_TELEM), (size_t)0);  // waits to fill the message
    f.robot.pushSamples(1);
    f.s.pump();
    CHECK_EQ(f.count(MSG_TELEM), (size_t)0);
    f.robot.pushSamples(2);  // oldest pending is now 3 ticks old -> flush
    f.s.pump();
    CHECK(f.count(MSG_TELEM) >= 1);

    Fx g;
    g.out.maxMsg = 157;  // MTU 160 -> one sample per TELEM
    g.s.pump();
    g.send(makeMsgT(MSG_STREAM_CONFIG, 1, sc));
    CHECK_EQ(g.s.samplesPerMessage(), (size_t)1);
    g.robot.pushSamples(4);
    g.s.pump();
    auto t = g.out.ofType(MSG_TELEM);
    CHECK_EQ(t.size(), (size_t)4);
    CHECK_EQ(t[0].size(), HEADER_SIZE + sizeof(TelemHeader) + telemetry::SAMPLE_SIZE);

    Fx h;
    h.out.maxMsg = 100;  // too small for a sample: dropped and counted
    h.send(makeMsgT(MSG_STREAM_CONFIG, 1, sc));
    h.robot.pushSamples(5);
    h.s.pump();
    CHECK_EQ(h.count(MSG_TELEM), (size_t)0);
    CHECK_EQ(h.s.telemDropped(), 5u);
}

TEST(link_telem_drops_when_tx_full_never_blocks) {
    Fx f;
    f.out.capacity = LinkSession::RESERVE_LIVE + 1;
    StreamConfigPayload sc{1, 1, 0, 0};
    f.send(makeMsgT(MSG_STREAM_CONFIG, 1, sc));
    f.out.drain();
    f.out.pending = 1;  // only RESERVE_LIVE slots free
    f.robot.pushSamples(6);
    f.s.pump();
    CHECK_EQ(f.count(MSG_TELEM), (size_t)0);
    CHECK_EQ(f.s.telemDropped(), 6u);
    // STATUS reports the drops
    f.out.drain();
    f.robot.now += 2000;
    f.s.pump();
    auto st = f.out.ofType(MSG_STATUS);
    CHECK(!st.empty());
    CHECK_EQ(payloadOf<StatusPayload>(st.back()).telem_dropped, 6u);
    // stream resumes once there is room; seq gap shows the loss
    f.out.drain();
    f.robot.pushSamples(3);
    f.s.pump();
    auto t = f.out.ofType(MSG_TELEM);
    CHECK_EQ(t.size(), (size_t)1);
    CHECK_EQ(f.samplesOf(t[0])[0].seq, 7u);
}

TEST(link_logs_forwarded_only_when_enabled) {
    Fx f;
    f.robot.logs.push_back("[Main] hello");
    f.s.pump();
    CHECK_EQ(f.count(MSG_LOG), (size_t)0);
    StreamConfigPayload sc{0, 0, 1, 0};
    f.send(makeMsgT(MSG_STREAM_CONFIG, 1, sc));
    CHECK(f.robot.logForwarding);
    f.s.pump();
    auto logs = f.out.ofType(MSG_LOG);
    CHECK_EQ(logs.size(), (size_t)1);
    std::string text((const char*)logs[0].data() + HEADER_SIZE + sizeof(LogPayload),
                     logs[0].size() - HEADER_SIZE - sizeof(LogPayload));
    CHECK(text == "[Main] hello");
    f.s.reset();  // disconnect turns forwarding off
    CHECK(!f.robot.logForwarding);
}

// ---------------------------------------------------------------------------
// DUMP
// ---------------------------------------------------------------------------

static std::vector<std::vector<uint8_t>> runDump(Fx& f, uint32_t from, uint32_t max, uint16_t seq) {
    DumpPayload d{from, max};
    f.send(makeMsgT(MSG_DUMP, seq, d));
    for (int i = 0; i < 200 && f.s.jobsPending(); i++) {
        f.out.drain();
        f.s.pump();
    }
    return f.out.ofType(MSG_DUMP_DATA);
}

TEST(link_dump_paced_by_tx_space_then_end) {
    Fx f;
    f.out.capacity = 5;  // at most 2 DUMP_DATA per pump (RESERVE_JOBS = 2)
    f.robot.pushSamples(20);
    DumpPayload d{0, 0};
    f.send(makeMsgT(MSG_DUMP, 11, d));
    CHECK(f.out.ofType(MSG_DUMP_DATA).size() <= 3);
    for (int i = 0; i < 100 && f.s.jobsPending(); i++) {
        f.out.drain();
        f.s.pumpJobs();
    }
    auto dd = f.out.ofType(MSG_DUMP_DATA);
    std::vector<uint32_t> seqs;
    for (auto& m : dd) {
        CHECK_EQ(hdr(m).seq, 11);
        CHECK_EQ(hdr(m).flags & (HF_REPLY | HF_REPLAY), HF_REPLY | HF_REPLAY);
        for (auto& s : f.samplesOf(m)) seqs.push_back(s.seq);
    }
    CHECK_EQ(seqs.size(), (size_t)20);
    for (size_t i = 0; i < seqs.size(); i++) CHECK_EQ(seqs[i], (uint32_t)(i + 1));
    auto end = f.out.ofType(MSG_DUMP_END);
    CHECK_EQ(end.size(), (size_t)1);
    DumpEndPayload e = payloadOf<DumpEndPayload>(end[0]);
    CHECK_EQ(e.count, 20u);
    CHECK_EQ(e.first_seq, 1u);
    CHECK_EQ(e.last_seq, 20u);
    CHECK_EQ(e.status, ST_OK);
    CHECK_EQ(hdr(end[0]).seq, 11);
}

TEST(link_dump_range_busy_cancel_and_empty) {
    Fx f;
    // empty ring -> immediate DUMP_END
    DumpPayload d{0, 0};
    f.send(makeMsgT(MSG_DUMP, 1, d));
    auto end = f.out.ofType(MSG_DUMP_END);
    CHECK_EQ(end.size(), (size_t)1);
    CHECK_EQ(payloadOf<DumpEndPayload>(end[0]).count, 0u);
    CHECK(!f.s.jobsPending());

    f.robot.pushSamples(30);
    f.out.clear();
    auto dd = runDump(f, 5, 7, 2);
    std::vector<uint32_t> seqs;
    for (auto& m : dd)
        for (auto& s : f.samplesOf(m)) seqs.push_back(s.seq);
    CHECK_EQ(seqs.size(), (size_t)7);
    CHECK_EQ(seqs.front(), 5u);
    CHECK_EQ(seqs.back(), 11u);

    // second DUMP while one is active -> DUMP_END(ST_BUSY) for the new request
    f.out.clear();
    f.out.capacity = 3;  // stalls the first dump after one message
    d = {0, 0};
    f.send(makeMsgT(MSG_DUMP, 3, d));
    CHECK(f.s.jobsPending());
    f.out.drain();
    f.send(makeMsgT(MSG_DUMP, 4, d));
    end = f.out.ofType(MSG_DUMP_END);
    CHECK_EQ(end.size(), (size_t)1);
    CHECK_EQ(hdr(end[0]).seq, 4);
    CHECK_EQ(payloadOf<DumpEndPayload>(end[0]).status, ST_BUSY);
    CHECK(f.s.jobsPending());

    // cancel -> DUMP_END(ST_BUSY) with what was sent so far
    f.out.drain();
    f.send(makeMsg(MSG_DUMP_CANCEL, 5));
    CHECK(!f.s.jobsPending());
    end = f.out.ofType(MSG_DUMP_END);
    DumpEndPayload e = payloadOf<DumpEndPayload>(end.back());
    CHECK_EQ(hdr(end.back()).seq, 5);
    CHECK_EQ(e.status, ST_BUSY);
    CHECK(e.count > 0);
    CHECK_EQ(e.first_seq, 1u);

    // cancel with nothing running
    f.out.drain();
    f.send(makeMsg(MSG_DUMP_CANCEL, 6));
    CHECK_EQ(payloadOf<DumpEndPayload>(f.out.ofType(MSG_DUMP_END).back()).status, ST_OK);

    // WiFi session: DUMP not supported (use GET /api/telemetry)
    rt::FakeOutput o;
    LinkSession w(f.robot, o, SRC_WIFI, false);
    w.reset();
    auto m = makeMsgT(MSG_DUMP, 7, d);
    w.handle(m.data(), m.size());
    CHECK_EQ(payloadOf<AckPayload>(o.sent.back()).status, ST_NOT_ALLOWED);
}

TEST(link_dump_skips_samples_overwritten_during_dump) {
    rt::FakeRobot robot(10, 16);
    rt::FakeOutput out;
    out.capacity = 3;
    LinkSession s(robot, out, SRC_BLE, true);
    s.reset();
    robot.pushSamples(10);  // seq 1..10 (ring full)
    DumpPayload d{0, 0};
    auto m = makeMsgT(MSG_DUMP, 1, d);
    s.handle(m.data(), m.size());
    robot.pushSamples(5);  // overwrite 1..5 before they are sent
    for (int i = 0; i < 50 && s.jobsPending(); i++) {
        out.drain();
        s.pumpJobs();
    }
    auto end = out.ofType(MSG_DUMP_END);
    CHECK_EQ(end.size(), (size_t)1);
    DumpEndPayload e = payloadOf<DumpEndPayload>(end[0]);
    CHECK_EQ(e.status, ST_OK);
    CHECK_EQ(e.last_seq, 10u);  // range fixed at request time
    CHECK(e.count <= 10u);
    CHECK(e.first_seq >= 1u);
}

// ---------------------------------------------------------------------------
// OTA over the link
// ---------------------------------------------------------------------------

TEST(link_ota_flow) {
    Fx f;
    std::vector<uint8_t> img(700);
    for (size_t i = 0; i < img.size(); i++) img[i] = (uint8_t)(i ^ 0x5A);
    auto sha = rt::fakeDigest(img);
    OtaBeginPayload b{};
    b.size = (uint32_t)img.size();
    memcpy(b.sha256, sha.data(), 32);

    f.robot.idle = false;
    f.send(makeMsgT(MSG_OTA_BEGIN, 1, b));
    CHECK_EQ(f.lastAck().status, ST_NOT_ALLOWED);
    f.robot.idle = true;
    f.send(makeMsgT(MSG_OTA_BEGIN, 2, b));
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK_EQ(f.lastAck().for_type, MSG_OTA_BEGIN);
    f.send(makeMsgT(MSG_OTA_BEGIN, 3, b));
    CHECK_EQ(f.lastAck().status, ST_BUSY);

    size_t chunk = otaChunkForMtu(517);  // 506
    uint32_t off = 0;
    uint16_t seq = 10;
    // send chunk 2 first (lost chunk 1): rejected with resume offset
    {
        OtaDataPayload dp{(uint32_t)chunk};
        f.send(makeMsg(MSG_OTA_DATA, seq++, &dp, sizeof(dp), img.data() + chunk, img.size() - chunk));
        auto st = payloadOf<OtaStatusPayload>(f.out.ofType(MSG_OTA_STATUS).back());
        CHECK_EQ(st.status, ST_BAD_ARG);
        CHECK_EQ(st.received, 0u);
    }
    while (off < img.size()) {
        size_t n = std::min(chunk, img.size() - off);
        OtaDataPayload dp{off};
        // Built by hand: at MTU 517 otaChunkForMtu() yields 514-byte messages,
        // 2 bytes over MAX_MESSAGE, which buildMessage() refuses. The robot
        // accepts anything up to MTU - 3.
        std::vector<uint8_t> m(HEADER_SIZE + sizeof(dp) + n);
        MsgHeader mh{MSG_OTA_DATA, 0, seq++};
        memcpy(m.data(), &mh, HEADER_SIZE);
        memcpy(m.data() + HEADER_SIZE, &dp, sizeof(dp));
        memcpy(m.data() + HEADER_SIZE + sizeof(dp), img.data() + off, n);
        CHECK(m.size() <= 514);
        f.send(m);
        auto st = payloadOf<OtaStatusPayload>(f.out.ofType(MSG_OTA_STATUS).back());
        CHECK_EQ(st.status, ST_OK);
        off += (uint32_t)n;
        CHECK_EQ(st.received, off);
    }
    // motion is refused while OTA runs
    f.send(makeMsg(MSG_HEARTBEAT, seq++));
    CHECK_EQ(f.lastAck().status, ST_BUSY);

    f.send(makeMsg(MSG_OTA_END, seq++));
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK(f.robot.ota.succeeded());
    CHECK(f.robot.flash.image == img);

    // abort path
    f.send(makeMsgT(MSG_OTA_BEGIN, seq++, b));
    f.send(makeMsg(MSG_OTA_ABORT, seq++));
    CHECK_EQ(f.lastAck().status, ST_OK);
    CHECK(!f.robot.ota.active());
    f.send(makeMsg(MSG_OTA_END, seq++));
    CHECK_EQ(f.lastAck().status, ST_NOT_ALLOWED);
}
