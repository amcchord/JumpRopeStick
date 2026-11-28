// Tests for the telemetry ring, event ring and event names (main/core/robot_telemetry.*).
#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include "jrs/telemetry_schema.h"
#include "minitest.h"
#include "robot_telemetry.h"
#include "robot_test_support.h"

using namespace jrs;
using namespace jrs::robot;

namespace {

Sample mk(uint32_t marker) {
    Sample s{};
    s.t_ms = marker * 10;
    s.drive_l = (float)marker;
    return s;
}

}  // namespace

TEST(telemetry_ring_empty) {
    std::vector<Sample> buf(8);
    TelemetryRing r;
    r.init(buf.data(), 8);
    CHECK_EQ(r.capacity(), 8u);
    CHECK_EQ(r.newestSeq(), 0u);
    CHECK_EQ(r.oldestSeq(), 0u);
    CHECK_EQ(r.count(), 0u);
    Sample out[4];
    CHECK_EQ(r.copySince(0, out, 4), (size_t)0);
    CHECK(!r.copySeq(1, out));
    CHECK(!r.copySeq(0, out));
}

TEST(telemetry_ring_push_assigns_seq_and_wraps) {
    std::vector<Sample> buf(8);
    TelemetryRing r;
    r.init(buf.data(), 8);
    for (uint32_t i = 1; i <= 5; i++) {
        Sample s = mk(i);
        CHECK_EQ(r.push(s), i);
        CHECK_EQ(s.seq, i);
    }
    CHECK_EQ(r.oldestSeq(), 1u);
    CHECK_EQ(r.newestSeq(), 5u);
    CHECK_EQ(r.count(), 5u);
    for (uint32_t i = 6; i <= 21; i++) {
        Sample s = mk(i);
        r.push(s);
    }
    CHECK_EQ(r.newestSeq(), 21u);
    CHECK_EQ(r.oldestSeq(), 14u);
    CHECK_EQ(r.count(), 8u);
    Sample s;
    CHECK(!r.copySeq(13, &s));
    CHECK(r.copySeq(14, &s));
    CHECK_EQ(s.seq, 14u);
    CHECK_EQ(s.drive_l, 14.0f);
    CHECK(r.copySeq(21, &s));
    CHECK_EQ(s.seq, 21u);
    CHECK(!r.copySeq(22, &s));
}

TEST(telemetry_ring_copy_since_and_max) {
    std::vector<Sample> buf(10);
    TelemetryRing r;
    r.init(buf.data(), 10);
    for (uint32_t i = 1; i <= 25; i++) {
        Sample s = mk(i);
        r.push(s);
    }
    Sample out[32];
    // since older than the ring -> starts at the oldest retained
    size_t n = r.copySince(0, out, 32);
    CHECK_EQ(n, (size_t)10);
    CHECK_EQ(out[0].seq, 16u);
    CHECK_EQ(out[9].seq, 25u);
    // since inside the ring
    n = r.copySince(20, out, 32);
    CHECK_EQ(n, (size_t)5);
    CHECK_EQ(out[0].seq, 21u);
    // max limits from the oldest end
    n = r.copySince(16, out, 3);
    CHECK_EQ(n, (size_t)3);
    CHECK_EQ(out[0].seq, 17u);
    CHECK_EQ(out[2].seq, 19u);
    // nothing newer
    CHECK_EQ(r.copySince(25, out, 32), (size_t)0);
    CHECK_EQ(r.copySince(99, out, 32), (size_t)0);
}

TEST(telemetry_ring_without_storage_is_inert) {
    TelemetryRing r;
    r.init(nullptr, 100);
    Sample s = mk(1);
    CHECK_EQ(r.push(s), 0u);
    CHECK_EQ(r.capacity(), 0u);
    Sample out[2];
    CHECK_EQ(r.copySince(0, out, 2), (size_t)0);
}

TEST(telemetry_ring_concurrent_writer_and_readers) {
    // One producer, two readers. Readers must only ever see whole samples
    // (marker == seq) in strictly increasing seq order.
    std::vector<Sample> buf(64);
    rt::MutexLock lock;
    TelemetryRing r;
    r.init(buf.data(), 64, &lock);
    const uint32_t N = 20000;
    std::atomic<bool> done{false};
    std::atomic<int> errors{0};

    std::thread writer([&] {
        for (uint32_t i = 1; i <= N; i++) {
            Sample s{};
            s.drive_l = (float)i;
            s.drive_r = (float)i;
            s.t_ms = i;
            r.push(s);
        }
        done = true;
    });
    auto reader = [&] {
        uint32_t since = 0;
        Sample out[16];
        while (!done || since < r.newestSeq()) {
            size_t n = r.copySince(since, out, 16);
            for (size_t k = 0; k < n; k++) {
                if (out[k].seq <= since) errors++;
                if (out[k].drive_l != (float)out[k].seq || out[k].drive_r != (float)out[k].seq ||
                    out[k].t_ms != out[k].seq)
                    errors++;
                since = out[k].seq;
            }
        }
    };
    std::thread r1(reader), r2(reader);
    writer.join();
    r1.join();
    r2.join();
    CHECK_EQ(errors.load(), 0);
    CHECK_EQ(r.newestSeq(), N);
}

TEST(event_ring_record_wrap_and_text) {
    std::vector<EventEntry> buf(4);
    EventRing ev;
    ev.init(buf.data(), 4);
    CHECK_EQ(ev.newestIndex(), 0u);
    CHECK_EQ(ev.record(telemetry::EV_BOOT, 1.0f, 0.0f, 100), 1u);
    CHECK_EQ(ev.record(telemetry::EV_MARK, 7.0f, 0.0f, 200, "hello"), 2u);
    std::string longText(100, 'x');
    CHECK_EQ(ev.record(telemetry::EV_MARK, 8.0f, 0.0f, 300, longText.c_str()), 3u);
    CHECK_EQ(ev.record(telemetry::EV_MARK, 9.0f, 0.0f, 400, "abcdef", 3), 4u);

    EventEntry out[8];
    size_t n = ev.copySince(0, out, 8);
    CHECK_EQ(n, (size_t)4);
    CHECK_EQ(out[0].ev.code, (uint16_t)telemetry::EV_BOOT);
    CHECK_EQ(out[0].textLen, 0);
    CHECK_EQ(out[1].ev.t_ms, 200u);
    CHECK_EQ(out[1].textLen, 5);
    CHECK(memcmp(out[1].text, "hello", 5) == 0);
    CHECK_EQ(out[2].textLen, (uint8_t)EVENT_TEXT_MAX);
    CHECK_EQ(out[3].textLen, 3);
    CHECK(memcmp(out[3].text, "abc", 3) == 0);

    // wrap: oldest drops off
    ev.record(telemetry::EV_ACTION, 4.0f, 0.0f, 500);
    ev.record(telemetry::EV_ACTION, 5.0f, 0.0f, 600);
    CHECK_EQ(ev.oldestIndex(), 3u);
    CHECK_EQ(ev.newestIndex(), 6u);
    n = ev.copySince(0, out, 8);
    CHECK_EQ(n, (size_t)4);
    CHECK_EQ(out[0].ev.index, 3u);
    n = ev.copySince(5, out, 8);
    CHECK_EQ(n, (size_t)1);
    CHECK_EQ(out[0].ev.index, 6u);
    CHECK_EQ(out[0].ev.a, 5.0f);
}

TEST(event_ring_concurrent_producers) {
    std::vector<EventEntry> buf(256);
    rt::MutexLock lock;
    EventRing ev;
    ev.init(buf.data(), 256, &lock);
    auto producer = [&](float tag) {
        for (int i = 0; i < 5000; i++) ev.record(telemetry::EV_MARK, tag, (float)i, (uint32_t)i, "t");
    };
    std::thread a(producer, 1.0f), b(producer, 2.0f);
    a.join();
    b.join();
    CHECK_EQ(ev.newestIndex(), 10000u);
    EventEntry out[256];
    size_t n = ev.copySince(0, out, 256);
    CHECK_EQ(n, (size_t)256);
    for (size_t i = 1; i < n; i++) CHECK_EQ(out[i].ev.index, out[i - 1].ev.index + 1);
}

TEST(event_names_match_schema_json) {
    // Every schema event code must map to the same name as in SCHEMA_JSON:
    //   "<code>":{"a":...,"b":...,"desc":...,"name":"<name>"}
    std::string json(telemetry::SCHEMA_JSON, telemetry::SCHEMA_JSON_LEN);
    size_t evPos = json.find("\"events\":{");
    CHECK(evPos != std::string::npos);
    int checked = 0;
    for (uint16_t code = 1; code <= 60; code++) {
        std::string key = "\"" + std::to_string(code) + "\":{\"a\"";
        size_t k = json.find(key, evPos);
        if (k == std::string::npos) {
            CHECK(strcmp(eventName(code), "unknown") == 0);
            continue;
        }
        size_t nameKey = json.find("\"name\":\"", k);
        size_t start = nameKey + 8;
        size_t end = json.find('"', start);
        std::string name = json.substr(start, end - start);
        if (name != eventName(code)) {
            printf("    event %u: schema '%s' vs code '%s'\n", code, name.c_str(), eventName(code));
        }
        CHECK(name == eventName(code));
        checked++;
    }
    CHECK_EQ(checked, 21);
}
