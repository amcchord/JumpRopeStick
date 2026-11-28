// Tests for bridge/src/core/bridge_telemetry_peek (display values from TELEM / STATUS / INFO).
#include <cstring>
#include <string>

#include "bridge_test_support.h"
#include "minitest.h"
#include "bridge_telemetry_peek.h"

using namespace jrs;
using namespace jrs::bridge;
using bt::Bytes;

TEST(telem_peek_takes_newest_sample_of_message) {
    TelemetryPeek p;
    Bytes m = bt::telemMessage(3, [](uint8_t i, telemetry::Sample& s) {
        s.seq = 100 + i;
        s.mode = (i == 2) ? telemetry::MODE_ND_BALANCING : telemetry::MODE_ND_TIPPING;
        s.input = telemetry::INPUT_LINK;
        s.flags = telemetry::FLAG_LINK_CONTROL | telemetry::FLAG_CAN_OK;
        s.pitch_rad = -1.5f + 0.01f * i;
        s.vbus_v = 24.0f + i;
    });
    CHECK(p.onRobotMessage(m.data(), m.size(), 5000));
    const RobotView& v = p.view();
    CHECK(v.telemValid);
    CHECK_EQ(v.telemSeq, 102u);
    CHECK_EQ(v.mode, telemetry::MODE_ND_BALANCING);
    CHECK_EQ(v.input, telemetry::INPUT_LINK);
    CHECK_NEAR(v.pitchRad, -1.48, 1e-5);
    CHECK_NEAR(v.vbusV, 26.0, 1e-5);
    CHECK_EQ(v.telemMsgs, 1u);

    uint8_t mode = 0;
    CHECK(p.mode(5000, mode));
    CHECK_EQ(mode, telemetry::MODE_ND_BALANCING);
    CHECK(p.leaseHeld(5000));
    CHECK(!p.estopActive(5000));
    CHECK(p.telemFresh(5000 + PEEK_FRESH_MS));
    CHECK(!p.telemFresh(5001 + PEEK_FRESH_MS));
    CHECK(!p.mode(5001 + PEEK_FRESH_MS, mode));
}

TEST(telem_peek_rejects_truncated_or_unknown_layouts) {
    TelemetryPeek p;
    auto fill = [](uint8_t, telemetry::Sample& s) { s.pitch_rad = 1.0f; };

    Bytes truncated = bt::telemMessage(2, fill);
    truncated.resize(truncated.size() - 1);
    CHECK(!p.onRobotMessage(truncated.data(), truncated.size(), 1));

    Bytes smallStride = bt::telemMessage(1, fill, 0, (uint16_t)(telemetry::SAMPLE_SIZE - 2));
    CHECK(!p.onRobotMessage(smallStride.data(), smallStride.size(), 1));

    Bytes empty = bt::telemMessage(0, fill);
    CHECK(!p.onRobotMessage(empty.data(), empty.size(), 1));

    Bytes headerOnly = bt::message(MSG_TELEM, 0, 0);
    CHECK(!p.onRobotMessage(headerOnly.data(), headerOnly.size(), 1));

    CHECK(!p.view().telemValid);
    CHECK_EQ(p.view().telemRejected, 4u);

    // Larger stride (appended fields): prefix is still readable.
    Bytes wide = bt::telemMessage(2, [](uint8_t i, telemetry::Sample& s) { s.vbus_v = 10.0f + i; }, 0,
                                  (uint16_t)(telemetry::SAMPLE_SIZE + 6));
    CHECK(p.onRobotMessage(wide.data(), wide.size(), 1));
    CHECK_NEAR(p.view().vbusV, 11.0, 1e-5);
}

TEST(telem_peek_ignores_dump_replay) {
    TelemetryPeek p;
    auto fill = [](uint8_t, telemetry::Sample& s) { s.mode = telemetry::MODE_ESTOP; };
    Bytes dump = bt::telemMessage(1, fill, HF_REPLAY, telemetry::SAMPLE_SIZE, MSG_DUMP_DATA);
    Bytes replayFlag = bt::telemMessage(1, fill, HF_REPLAY);
    CHECK(!p.onRobotMessage(dump.data(), dump.size(), 1));
    CHECK(!p.onRobotMessage(replayFlag.data(), replayFlag.size(), 1));
    CHECK(!p.view().telemValid);
}

TEST(status_peek_gives_mode_lease_and_estop) {
    TelemetryPeek p;
    Bytes st = bt::statusMessage(telemetry::MODE_ESTOP, 0);
    CHECK(p.onRobotMessage(st.data(), st.size(), 2000));
    CHECK(p.view().statusValid);
    CHECK_EQ(p.view().status.loop_hz, 1000);
    uint8_t m;
    CHECK(p.mode(2000, m));
    CHECK_EQ(m, telemetry::MODE_ESTOP);
    CHECK(p.estopActive(2000));
    CHECK(!p.leaseHeld(2000));
    CHECK_EQ(p.lastStateAtMs(), 2000u);

    // Newer TELEM wins over older STATUS...
    Bytes t = bt::telemMessage(1, [](uint8_t, telemetry::Sample& s) {
        s.mode = telemetry::MODE_IDLE;
        s.flags = telemetry::FLAG_LINK_CONTROL;
    });
    CHECK(p.onRobotMessage(t.data(), t.size(), 2100));
    CHECK(p.mode(2100, m));
    CHECK_EQ(m, telemetry::MODE_IDLE);
    CHECK(!p.estopActive(2100));
    CHECK(p.leaseHeld(2100));
    CHECK_EQ(p.lastStateAtMs(), 2100u);

    // ...and newer STATUS wins over older TELEM.
    Bytes st2 = bt::statusMessage(telemetry::MODE_ND_TIPPING, 1);
    CHECK(p.onRobotMessage(st2.data(), st2.size(), 2200));
    CHECK(p.mode(2200, m));
    CHECK_EQ(m, telemetry::MODE_ND_TIPPING);

    // FLAG_ESTOP in the newest TELEM counts as e-stop too.
    Bytes t2 = bt::telemMessage(1, [](uint8_t, telemetry::Sample& s) {
        s.mode = telemetry::MODE_IDLE;
        s.flags = telemetry::FLAG_ESTOP;
    });
    CHECK(p.onRobotMessage(t2.data(), t2.size(), 2300));
    CHECK(p.estopActive(2300));

    // Short STATUS is ignored.
    Bytes shortSt = bt::message(MSG_STATUS, 0, 0, "abc", 3);
    CHECK(!p.onRobotMessage(shortSt.data(), shortSt.size(), 2400));

    p.reset();
    CHECK(!p.mode(2400, m));
    CHECK(!p.estopActive(2400));
}

TEST(info_peek_captures_fw_version_and_name) {
    TelemetryPeek p;
    InfoPayload info{};
    info.protocol_version = PROTOCOL_VERSION;
    info.schema_hash = telemetry::SCHEMA_HASH;
    memset(info.fw_version, 'v', sizeof(info.fw_version));  // full width, no NUL
    copyFixedString(info.name, sizeof(info.name), "JRS-1A2B");
    Bytes m = bt::message(MSG_INFO, HF_REPLY, 1, &info, sizeof(info));
    CHECK(p.onRobotMessage(m.data(), m.size(), 10));
    CHECK(p.view().infoValid);
    CHECK_EQ(p.view().schemaHash, telemetry::SCHEMA_HASH);
    CHECK_EQ(strlen(p.view().fwVersion), sizeof(info.fw_version));
    CHECK(std::string(p.view().name) == "JRS-1A2B");
}

TEST(mode_names_match_schema_json) {
    const uint8_t modes[] = {telemetry::MODE_IDLE,         telemetry::MODE_SELF_RIGHT_PREP, telemetry::MODE_SELF_RIGHT_PUSH,
                             telemetry::MODE_ND_SELF_RIGHT, telemetry::MODE_ND_TIPPING,      telemetry::MODE_ND_BALANCING,
                             telemetry::MODE_ND_EXITING,    telemetry::MODE_GROUND_SLAP,     telemetry::MODE_ESTOP,
                             telemetry::MODE_OTA};
    std::string json(telemetry::SCHEMA_JSON, telemetry::SCHEMA_JSON_LEN);
    for (uint8_t m : modes) {
        std::string needle = "\"" + std::to_string(m) + "\":\"" + modeName(m) + "\"";
        if (json.find(needle) == std::string::npos) {
            minitest::fail(__FILE__, __LINE__, "schema has no " + needle);
        }
    }
    CHECK(std::string(modeName(200)) == "unknown");
}

TEST(schema_hash_mismatch_stops_sample_decoding) {
    TelemetryPeek p;
    auto fill = [](uint8_t, telemetry::Sample& s) { s.pitch_rad = 0.5f; };
    Bytes t = bt::telemMessage(1, fill);
    CHECK(p.onRobotMessage(t.data(), t.size(), 1));
    CHECK(p.telemFresh(1));

    InfoPayload info{};
    info.schema_hash = telemetry::SCHEMA_HASH ^ 1u;
    Bytes m = bt::message(MSG_INFO, HF_REPLY, 0xFF01, &info, sizeof(info));
    CHECK(p.onRobotMessage(m.data(), m.size(), 2));
    CHECK(p.view().schemaMismatch);
    CHECK(!p.telemFresh(2));
    CHECK(!p.onRobotMessage(t.data(), t.size(), 3));
    CHECK(!p.view().telemValid);

    // STATUS is schema-independent and still used.
    Bytes st = bt::statusMessage(telemetry::MODE_IDLE);
    CHECK(p.onRobotMessage(st.data(), st.size(), 4));
    uint8_t mode = 99;
    CHECK(p.mode(4, mode));
    CHECK_EQ(mode, telemetry::MODE_IDLE);

    // Matching hash (e.g. after a robot update) re-enables decoding.
    info.schema_hash = telemetry::SCHEMA_HASH;
    m = bt::message(MSG_INFO, HF_REPLY, 0xFF02, &info, sizeof(info));
    CHECK(p.onRobotMessage(m.data(), m.size(), 5));
    CHECK(!p.view().schemaMismatch);
    CHECK(p.onRobotMessage(t.data(), t.size(), 6));
    CHECK(p.telemFresh(6));
}
