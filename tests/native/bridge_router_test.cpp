// Tests for bridge/src/core/bridge_router (routing, local commands, counters).
#include <algorithm>

#include "bridge_router.h"
#include "bridge_test_support.h"
#include "minitest.h"

using namespace jrs;
using namespace jrs::bridge;
using bt::Bytes;

namespace {

void feed(Router& r, const Bytes& bytes) { r.onSerialBytes(bytes.data(), bytes.size()); }
void feedMsg(Router& r, const Bytes& msg) { feed(r, bt::frame(msg)); }
// Change one byte of an encoded frame without introducing a 0x00 delimiter.
void corrupt(Bytes& f, size_t i) { f[i] = (f[i] == 0x55) ? 0x56 : 0x55; }

}  // namespace

TEST(robot_bound_range_is_forwarded_unchanged_when_connected) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);

    PingPayload p{0xA5A5A5A5u};
    Bytes ping = bt::message(MSG_PING, 0, 42, &p, sizeof(p));
    Bytes last = bt::message(0x3F, 0, 43);  // top of the host->robot range
    feedMsg(r, ping);
    feedMsg(r, last);

    CHECK_EQ(io.toRobot.size(), 2u);
    CHECK(io.toRobot[0] == ping);
    CHECK(io.toRobot[1] == last);
    CHECK_EQ(r.counters().to_robot, 2u);
    CHECK_EQ(r.counters().dropped, 0u);
    CHECK_EQ(r.counters().host_frames, 2u);
    CHECK(io.takeFrames().empty());  // nothing echoed to the host
}

TEST(robot_bound_while_disconnected_gets_not_connected_ack) {
    bt::FakeIo io;  // BL_IDLE
    Router r(io);
    feedMsg(r, bt::message(MSG_HEARTBEAT, 0, 0x1234));

    CHECK(io.toRobot.empty());
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    auto h = bt::header(frames[0]);
    CHECK_EQ(h.type, MSG_BRIDGE_ACK);
    CHECK_EQ(h.seq, 0x1234);
    CHECK(h.flags & HF_REPLY);
    auto a = bt::payload<AckPayload>(frames[0]);
    CHECK_EQ(a.for_type, MSG_HEARTBEAT);
    CHECK_EQ(a.status, ST_NOT_CONNECTED);
    CHECK_EQ(r.counters().dropped, 1u);
    CHECK_EQ(r.counters().drop_not_connected, 1u);

    // Scanning / connecting count as "not connected" too.
    io.link.state = BL_CONNECTING;
    feedMsg(r, bt::message(MSG_GET_INFO, 0, 7));
    frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_NOT_CONNECTED);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).for_type, MSG_GET_INFO);
}

TEST(ble_busy_and_link_loss_during_send_are_acked_and_counted) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);

    io.sendResult = SendResult::Busy;
    feedMsg(r, bt::message(MSG_GAMEPAD, 0, 5));
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_BUSY);
    CHECK_EQ(r.counters().drop_busy, 1u);

    io.sendResult = SendResult::NotConnected;
    feedMsg(r, bt::message(MSG_GAMEPAD, 0, 6));
    frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_NOT_CONNECTED);
    CHECK_EQ(r.counters().dropped, 2u);
    CHECK_EQ(r.counters().to_robot, 0u);
}

TEST(oversized_robot_bound_message_is_rejected_with_mtu_limit) {
    bt::FakeIo io;
    io.setConnected(100);  // 97 bytes per write
    Router r(io);

    std::vector<uint8_t> big(97 - HEADER_SIZE, 0x11);  // exactly MTU-3: fits
    feedMsg(r, bt::message(MSG_OTA_DATA, 0, 1, big.data(), big.size()));
    CHECK_EQ(io.toRobot.size(), 1u);
    CHECK(io.takeFrames().empty());

    big.push_back(0x22);  // MTU-2: too long
    feedMsg(r, bt::message(MSG_OTA_DATA, 0, 2, big.data(), big.size()));
    CHECK_EQ(io.toRobot.size(), 1u);
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    auto a = bt::payload<AckPayload>(frames[0]);
    CHECK_EQ(a.for_type, MSG_OTA_DATA);
    CHECK_EQ(a.status, ST_BAD_LENGTH);
    CHECK_EQ(a.value, 97);
    CHECK_EQ(bt::header(frames[0]).seq, 2);
    CHECK_EQ(r.counters().drop_too_long, 1u);

    // With MTU 517 the cap is MAX_MESSAGE (512), not 514.
    CHECK_EQ(maxMessageForMtu(517), MAX_MESSAGE);
    CHECK_EQ(maxMessageForMtu(23), 20u);
    CHECK_EQ(maxMessageForMtu(0), 20u);
}

TEST(non_routable_types_from_host_are_dropped_silently) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);
    for (uint8_t t : {0x00, 0x40, 0x44, 0x7F, 0xC0, 0xC3, 0xFF}) {
        feedMsg(r, bt::message(t, 0, 9));
    }
    CHECK(io.toRobot.empty());
    CHECK(io.takeFrames().empty());
    CHECK_EQ(r.counters().drop_bad_type, 7u);
    CHECK_EQ(r.counters().dropped, 7u);
}

TEST(get_status_reply_fills_bridge_status_payload) {
    bt::FakeIo io;
    io.setConnected(247, "JRS-BEEF");
    io.now = 123456;
    Router r(io);

    // Some traffic first: 1 forwarded, 1 robot notification, 1 drop, 1 CRC error.
    feedMsg(r, bt::message(MSG_HEARTBEAT, 0, 1));
    Bytes pong = bt::message(MSG_PONG, HF_REPLY, 1);
    r.onRobotMessage(pong.data(), pong.size());
    feedMsg(r, bt::message(0x44, 0, 1));
    Bytes bad = bt::frame(bt::message(MSG_PING, 0, 3));
    corrupt(bad, 3);
    feed(r, bad);
    io.takeFrames();

    feedMsg(r, bt::message(MSG_BRIDGE_GET_STATUS, 0, 0x0777));
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    auto h = bt::header(frames[0]);
    CHECK_EQ(h.type, MSG_BRIDGE_STATUS);
    CHECK_EQ(h.seq, 0x0777);
    CHECK(h.flags & HF_REPLY);
    CHECK_EQ(frames[0].size(), HEADER_SIZE + sizeof(BridgeStatusPayload));
    auto st = bt::payload<BridgeStatusPayload>(frames[0]);
    CHECK_EQ(st.state, BL_CONNECTED);
    CHECK_EQ(st.rssi, -55);
    CHECK_EQ(st.mtu, 247);
    CHECK_EQ(st.addr[0], 0x2B);
    CHECK_EQ(st.addr[5], 0x66);
    CHECK_EQ(st.protocol_version, PROTOCOL_VERSION);
    CHECK_EQ(st.uptime_ms, 123456u);
    CHECK_EQ(st.to_robot, 1u);
    CHECK_EQ(st.from_robot, 1u);
    CHECK_EQ(st.dropped, 1u);
    CHECK_EQ(st.crc_errors, 1u);
    CHECK(strncmp(st.robot_name, "JRS-BEEF", sizeof(st.robot_name)) == 0);
    CHECK_EQ(r.counters().local_commands, 1u);
}

TEST(unsolicited_status_and_logs_use_reserved_seq_range) {
    bt::FakeIo io;
    Router r(io);
    for (int i = 0; i < 300; i++) {  // wraps 0xFFFF -> 0xFF00
        r.sendUnsolicitedStatus();
    }
    r.sendLog(LL_WARN, "BLE", "hello robot");
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 301u);
    CHECK_EQ(bt::header(frames[0]).seq, BRIDGE_SEQ_FIRST);
    CHECK_EQ(bt::header(frames[255]).seq, BRIDGE_SEQ_LAST);
    CHECK_EQ(bt::header(frames[256]).seq, BRIDGE_SEQ_FIRST);
    for (auto& f : frames) {
        CHECK(isBridgeSeq(bt::header(f).seq));
        CHECK_EQ(bt::header(f).flags & HF_REPLY, 0);
    }
    auto& log = frames.back();
    CHECK_EQ(bt::header(log).type, MSG_BRIDGE_LOG);
    auto lp = bt::payload<LogPayload>(log);
    CHECK_EQ(lp.level, LL_WARN);
    CHECK_EQ(lp.t_ms, 1000u);
    CHECK(bt::tailText(log, sizeof(LogPayload)) == "[BLE] hello robot");

    // Very long log lines are truncated to fit one message.
    std::string longText(800, 'x');
    CHECK(r.sendLog(LL_INFO, "T", longText.c_str()));
    frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(frames[0].size(), MAX_MESSAGE);
}

TEST(connect_disconnect_and_unknown_local_commands) {
    bt::FakeIo io;
    Router r(io);

    const char* name = "JRS-1A2B";
    feedMsg(r, bt::message(MSG_BRIDGE_CONNECT, 0, 10, nullptr, 0, name, strlen(name)));
    CHECK_EQ(io.connects, 1);
    CHECK(io.lastFilter == "JRS-1A2B");
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(bt::header(frames[0]).type, MSG_BRIDGE_ACK);
    CHECK_EQ(bt::header(frames[0]).seq, 10);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).for_type, MSG_BRIDGE_CONNECT);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_OK);

    // Empty filter = first robot; trailing NULs are tolerated.
    const char nulTerminated[] = {'\0', '\0'};
    feedMsg(r, bt::message(MSG_BRIDGE_CONNECT, 0, 11, nullptr, 0, nulTerminated, 2));
    CHECK_EQ(io.connects, 2);
    CHECK(io.lastFilter.empty());
    io.takeFrames();

    // Too long / non-printable filters never reach the BLE layer.
    std::string tooLong(MAX_TARGET_LEN + 1, 'A');
    feedMsg(r, bt::message(MSG_BRIDGE_CONNECT, 0, 12, nullptr, 0, tooLong.data(), tooLong.size()));
    const char ctrl[] = {'J', 0x01};
    feedMsg(r, bt::message(MSG_BRIDGE_CONNECT, 0, 13, nullptr, 0, ctrl, 2));
    CHECK_EQ(io.connects, 2);
    frames = io.takeFrames();
    CHECK_EQ(frames.size(), 2u);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_BAD_ARG);
    CHECK_EQ(bt::payload<AckPayload>(frames[1]).status, ST_BAD_ARG);

    // Platform status is passed through.
    io.disconnectStatus = ST_BUSY;
    feedMsg(r, bt::message(MSG_BRIDGE_DISCONNECT, 0, 14));
    CHECK_EQ(io.disconnects, 1);
    frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).for_type, MSG_BRIDGE_DISCONNECT);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_BUSY);

    feedMsg(r, bt::message(0x9A, 0, 15));
    frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).for_type, 0x9A);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_UNKNOWN_TYPE);
    CHECK_EQ(r.counters().local_commands, 6u);
    CHECK(io.toRobot.empty());
}

TEST(scan_results_then_final_ack) {
    bt::FakeIo io;
    Router r(io);
    feedMsg(r, bt::message(MSG_BRIDGE_SCAN, 0, 0x0042));
    CHECK_EQ(io.scans, 1);
    CHECK_EQ(io.scanSeq, 0x0042);
    CHECK(io.takeFrames().empty());  // results come later

    const uint8_t a1[6] = {1, 2, 3, 4, 5, 6};
    const uint8_t a2[6] = {7, 8, 9, 10, 11, 12};
    r.sendScanResult(0x0042, a1, -40, "JRS-0001");
    r.sendScanResult(0x0042, a2, -80, "JRS-0002");
    r.sendScanDone(0x0042, ST_OK, 2);
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 3u);
    for (int i = 0; i < 2; i++) {
        auto h = bt::header(frames[i]);
        CHECK_EQ(h.type, MSG_BRIDGE_SCAN_RESULT);
        CHECK_EQ(h.seq, 0x0042);
        CHECK(h.flags & HF_REPLY);
    }
    auto sr = bt::payload<BridgeScanResultPayload>(frames[1]);
    CHECK_EQ(sr.rssi, -80);
    CHECK_EQ(sr.addr[0], 7);
    CHECK(bt::tailText(frames[1], sizeof(BridgeScanResultPayload)) == "JRS-0002");
    auto h = bt::header(frames[2]);
    CHECK_EQ(h.type, MSG_BRIDGE_ACK);
    CHECK(h.flags & HF_REPLY);
    CHECK(h.flags & HF_LAST);
    auto a = bt::payload<AckPayload>(frames[2]);
    CHECK_EQ(a.for_type, MSG_BRIDGE_SCAN);
    CHECK_EQ(a.value, 2);

    // A scan the platform cannot start is answered immediately.
    io.scanStatus = ST_BUSY;
    feedMsg(r, bt::message(MSG_BRIDGE_SCAN, 0, 0x0043));
    frames = io.takeFrames();
    CHECK_EQ(frames.size(), 1u);
    CHECK_EQ(bt::payload<AckPayload>(frames[0]).status, ST_BUSY);
    CHECK(bt::header(frames[0]).flags & HF_LAST);
}

TEST(crc_errors_and_garbage_are_counted_and_resync_works) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);

    Bytes good = bt::frame(bt::message(MSG_HEARTBEAT, 0, 1));
    Bytes damaged = good;
    corrupt(damaged, damaged.size() / 2);

    Bytes stream = {'r', 's', 't', ':', '0', 'x', '1', 0x00};  // boot-ROM noise + delimiter
    stream.insert(stream.end(), damaged.begin(), damaged.end());
    stream.insert(stream.end(), good.begin(), good.end());
    stream.insert(stream.end(), good.begin(), good.end());
    feed(r, stream);

    CHECK_EQ(io.toRobot.size(), 2u);
    CHECK_EQ(r.crcErrors(), 2u);  // the noise + the corrupted frame
    CHECK_EQ(r.counters().host_frames, 2u);

    // An over-long run without delimiters counts as one error too.
    Bytes junk(MAX_FRAME + 50, 0x55);
    junk.push_back(0x00);
    feed(r, junk);
    CHECK_EQ(r.crcErrors(), 3u);
    feed(r, good);
    CHECK_EQ(io.toRobot.size(), 3u);
}

TEST(robot_notifications_become_identical_serial_frames) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);

    std::vector<uint8_t> zeros(sizeof(InfoPayload), 0);
    Bytes info = bt::message(MSG_INFO, HF_REPLY, 77, zeros.data(), zeros.size());
    Bytes maxSize(MAX_MESSAGE - HEADER_SIZE, 0);
    for (size_t i = 0; i < maxSize.size(); i++) maxSize[i] = (uint8_t)i;  // includes zeros -> COBS
    Bytes dump = bt::message(MSG_DUMP_DATA, HF_REPLAY, 9, maxSize.data(), maxSize.size());

    r.onRobotMessage(info.data(), info.size());
    r.onRobotMessage(dump.data(), dump.size());
    auto frames = io.takeFrames();
    CHECK_EQ(frames.size(), 2u);
    CHECK(frames[0] == info);
    CHECK(frames[1] == dump);
    CHECK_EQ(r.counters().from_robot, 2u);

    // Malformed robot traffic is dropped, never forwarded.
    Bytes tooShort = {MSG_PONG, 0, 0};
    Bytes wrongRange = bt::message(MSG_PING, 0, 1);          // host->robot type
    Bytes impersonate = bt::message(MSG_BRIDGE_STATUS, 0, 1);  // bridge type
    Bytes tooLong(MAX_MESSAGE + 1, 0x41);
    r.onRobotMessage(tooShort.data(), tooShort.size());
    r.onRobotMessage(wrongRange.data(), wrongRange.size());
    r.onRobotMessage(impersonate.data(), impersonate.size());
    r.onRobotMessage(tooLong.data(), tooLong.size());
    CHECK(io.takeFrames().empty());
    CHECK_EQ(r.counters().drop_bad_robot, 4u);
    CHECK_EQ(r.counters().from_robot, 2u);
}

TEST(serial_tx_full_drops_whole_frames_and_counts) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);
    io.serialFull = true;
    Bytes pong = bt::message(MSG_PONG, HF_REPLY, 1);
    r.onRobotMessage(pong.data(), pong.size());
    CHECK_EQ(r.counters().from_robot, 0u);
    CHECK_EQ(r.counters().drop_serial_full, 1u);
    CHECK_EQ(r.counters().dropped, 1u);
    CHECK(io.serial.empty());

    io.serialFull = false;
    r.onRobotMessage(pong.data(), pong.size());
    CHECK_EQ(r.counters().from_robot, 1u);
    r.addExternalDrops(3);
    CHECK_EQ(r.counters().dropped, 4u);
    CHECK_EQ(r.counters().drop_external, 3u);
}

TEST(bridge_action_uses_reserved_seq_and_bridge_source) {
    bt::FakeIo io;
    Router r(io);
    uint16_t seq = 0;
    CHECK(r.sendAction(ACT_ESTOP, &seq) == SendResult::NotConnected);
    CHECK(io.toRobot.empty());

    io.setConnected();
    CHECK(r.sendAction(ACT_ESTOP, &seq) == SendResult::Ok);
    CHECK(isBridgeSeq(seq));
    CHECK_EQ(io.toRobot.size(), 1u);
    auto h = bt::header(io.toRobot[0]);
    CHECK_EQ(h.type, MSG_ACTION);
    CHECK_EQ(h.seq, seq);
    CHECK_EQ(h.flags, 0);
    auto ap = bt::payload<ActionPayload>(io.toRobot[0]);
    CHECK_EQ(ap.action, ACT_ESTOP);
    CHECK_NEAR(ap.arg0, ACTION_SOURCE_BRIDGE_SCREEN, 1e-6);
    CHECK_EQ(r.counters().to_robot, 1u);

    uint16_t seq2 = 0;
    CHECK(r.sendAction(ACT_CLEAR_ESTOP, &seq2) == SendResult::Ok);
    CHECK(seq2 != seq);
    CHECK(isBridgeSeq(seq2));
}

TEST(peek_is_fed_from_forwarded_traffic_and_reset_on_link_down) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);
    Bytes st = bt::statusMessage(telemetry::MODE_ND_BALANCING, 1);
    r.onRobotMessage(st.data(), st.size());
    uint8_t m = 0;
    CHECK(r.peek().mode(io.now, m));
    CHECK_EQ(m, telemetry::MODE_ND_BALANCING);
    r.onLinkDown();
    CHECK(!r.peek().mode(io.now, m));
}

TEST(multiple_frames_in_one_chunk_and_split_across_chunks) {
    bt::FakeIo io;
    io.setConnected();
    Router r(io);
    Bytes all;
    for (uint16_t s = 0; s < 20; s++) {
        Bytes f = bt::frame(bt::message(MSG_HEARTBEAT, 0, s));
        all.insert(all.end(), f.begin(), f.end());
    }
    // Feed in awkward chunk sizes.
    size_t off = 0, step = 1;
    while (off < all.size()) {
        size_t n = std::min(step, all.size() - off);
        r.onSerialBytes(all.data() + off, n);
        off += n;
        step = step * 3 % 17 + 1;
    }
    CHECK_EQ(io.toRobot.size(), 20u);
    for (uint16_t s = 0; s < 20; s++) {
        CHECK_EQ(bt::header(io.toRobot[s]).seq, s);
    }
    CHECK_EQ(r.crcErrors(), 0u);
}
