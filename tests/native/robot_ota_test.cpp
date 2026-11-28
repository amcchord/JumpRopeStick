// Tests for the OTA session state machine (main/core/robot_ota.*).
#include <vector>

#include "minitest.h"
#include "robot_ota.h"
#include "robot_test_support.h"

using namespace jrs;
using namespace jrs::robot;

namespace {

std::vector<uint8_t> image(size_t n) {
    std::vector<uint8_t> v(n);
    for (size_t i = 0; i < n; i++) v[i] = (uint8_t)(i * 7 + 3);
    return v;
}

struct Fixture {
    rt::FakeFlash flash;
    rt::FakeHasher hasher;
    OtaSession s{flash, hasher};
    std::vector<EventEntry> store = std::vector<EventEntry>(32);
    EventRing ev;
    Fixture() {
        ev.init(store.data(), 32);
        s.setEventRing(&ev);
    }
};

}  // namespace

TEST(ota_happy_path_in_order) {
    Fixture f;
    auto img = image(1000);
    auto sha = rt::fakeDigest(img);
    CHECK_EQ(f.s.begin((uint32_t)img.size(), sha.data(), OTA_SRC_LINK, true, 0), ST_OK);
    CHECK(f.s.active());
    CHECK_EQ(f.s.source(), OTA_SRC_LINK);
    for (size_t off = 0; off < img.size(); off += 300) {
        size_t n = std::min<size_t>(300, img.size() - off);
        CHECK_EQ(f.s.data((uint32_t)off, img.data() + off, n, 10), ST_OK);
    }
    CHECK_EQ(f.s.received(), 1000u);
    CHECK_EQ(f.s.end(20), ST_OK);
    CHECK(!f.s.active());
    CHECK(f.s.succeeded());
    CHECK(f.flash.image == img);
    CHECK_EQ(f.flash.finishes, 1);
    EventEntry e[4];
    CHECK_EQ(f.ev.copySince(0, e, 4), (size_t)2);
    CHECK_EQ(e[0].ev.code, (uint16_t)telemetry::EV_OTA_BEGIN);
    CHECK_EQ(e[0].ev.a, 1000.0f);
    CHECK_EQ(e[0].ev.b, (float)OTA_SRC_LINK);
    CHECK_EQ(e[1].ev.code, (uint16_t)telemetry::EV_OTA_END);
    CHECK_EQ(e[1].ev.a, 0.0f);
}

TEST(ota_rejects_out_of_order_and_resumes) {
    Fixture f;
    auto img = image(600);
    auto sha = rt::fakeDigest(img);
    CHECK_EQ(f.s.begin(600, sha.data(), OTA_SRC_WIFI, true, 0), ST_OK);
    CHECK_EQ(f.s.data(0, img.data(), 200, 1), ST_OK);
    // skipped chunk (lost packet): rejected, nothing written
    CHECK_EQ(f.s.data(400, img.data() + 400, 200, 2), ST_BAD_ARG);
    CHECK_EQ(f.s.received(), 200u);
    // duplicate retransmit also rejected
    CHECK_EQ(f.s.data(0, img.data(), 200, 3), ST_BAD_ARG);
    // resume from received()
    CHECK_EQ(f.s.data(f.s.received(), img.data() + 200, 200, 4), ST_OK);
    CHECK_EQ(f.s.data(400, img.data() + 400, 200, 5), ST_OK);
    // overflow past announced size
    CHECK_EQ(f.s.data(600, img.data(), 1, 6), ST_BAD_LENGTH);
    CHECK_EQ(f.s.end(7), ST_OK);
    CHECK(f.flash.image == img);
}

TEST(ota_sha_mismatch_fails_and_returns_to_idle) {
    Fixture f;
    auto img = image(256);
    auto sha = rt::fakeDigest(img);
    sha[5] ^= 0xFF;
    CHECK_EQ(f.s.begin(256, sha.data(), OTA_SRC_LINK, true, 0), ST_OK);
    CHECK_EQ(f.s.data(0, img.data(), 256, 1), ST_OK);
    CHECK_EQ(f.s.end(2), ST_FAILED);
    CHECK(!f.s.active());
    CHECK(!f.s.succeeded());
    CHECK_EQ(f.flash.finishes, 0);  // never switched boot partition
    CHECK_EQ(f.flash.aborts, 1);
    CHECK_EQ(f.hasher.aborts, 1);  // hash context released
    CHECK_EQ(f.s.lastStatus(), ST_FAILED);
    // a new session can start
    auto good = rt::fakeDigest(img);
    CHECK_EQ(f.s.begin(256, good.data(), OTA_SRC_LINK, true, 3), ST_OK);
}

TEST(ota_size_mismatch_at_end) {
    Fixture f;
    auto img = image(100);
    auto sha = rt::fakeDigest(img);
    CHECK_EQ(f.s.begin(100, sha.data(), OTA_SRC_LINK, true, 0), ST_OK);
    CHECK_EQ(f.s.data(0, img.data(), 50, 1), ST_OK);
    CHECK_EQ(f.s.end(2), ST_FAILED);
    CHECK(!f.s.active());
}

TEST(ota_timeout_aborts) {
    Fixture f;
    auto img = image(100);
    auto sha = rt::fakeDigest(img);
    CHECK_EQ(f.s.begin(100, sha.data(), OTA_SRC_WIFI, true, 1000), ST_OK);
    CHECK(!f.s.tick(1000 + OtaSession::TIMEOUT_MS));
    CHECK_EQ(f.s.data(0, img.data(), 10, 5000), ST_OK);  // activity resets the timer
    CHECK(!f.s.tick(5000 + OtaSession::TIMEOUT_MS));
    CHECK(f.s.tick(5001 + OtaSession::TIMEOUT_MS));
    CHECK(!f.s.active());
    CHECK_EQ(f.hasher.aborts, 1);
    CHECK_EQ(f.s.lastStatus(), ST_TIMEOUT);
    CHECK_EQ(f.s.data(10, img.data() + 10, 10, 20000), ST_NOT_ALLOWED);
    CHECK_EQ(f.s.end(20001), ST_NOT_ALLOWED);
}

TEST(ota_begin_preconditions) {
    Fixture f;
    uint8_t sha[32] = {};
    CHECK_EQ(f.s.begin(100, sha, OTA_SRC_LINK, false, 0), ST_NOT_ALLOWED);  // robot not idle
    CHECK_EQ(f.s.begin(0, sha, OTA_SRC_LINK, true, 0), ST_BAD_ARG);
    CHECK_EQ(f.s.begin(f.flash.maxSize + 1, sha, OTA_SRC_LINK, true, 0), ST_BAD_ARG);
    f.flash.failBegin = true;
    CHECK_EQ(f.s.begin(100, sha, OTA_SRC_LINK, true, 0), ST_FAILED);
    f.flash.failBegin = false;
    CHECK_EQ(f.s.begin(100, sha, OTA_SRC_LINK, true, 0), ST_OK);
    CHECK_EQ(f.s.begin(100, sha, OTA_SRC_WIFI, true, 0), ST_BUSY);  // one session at a time
    f.s.abort(ST_FAILED, 1);
    CHECK(!f.s.active());
    CHECK_EQ(f.flash.aborts, 1);
    CHECK_EQ(f.hasher.aborts, 1);
    f.s.abort(ST_FAILED, 2);  // idle: no-op
    CHECK_EQ(f.flash.aborts, 1);
}

TEST(ota_flash_write_failure_aborts) {
    Fixture f;
    auto img = image(100);
    auto sha = rt::fakeDigest(img);
    CHECK_EQ(f.s.begin(100, sha.data(), OTA_SRC_LINK, true, 0), ST_OK);
    f.flash.failWrite = true;
    CHECK_EQ(f.s.data(0, img.data(), 10, 1), ST_FAILED);
    CHECK(!f.s.active());
    CHECK_EQ(f.flash.aborts, 1);
    CHECK_EQ(f.hasher.aborts, 1);
}

TEST(ota_finalise_failure) {
    Fixture f;
    auto img = image(64);
    auto sha = rt::fakeDigest(img);
    f.flash.failFinish = true;
    CHECK_EQ(f.s.begin(64, sha.data(), OTA_SRC_LINK, true, 0), ST_OK);
    CHECK_EQ(f.s.data(0, img.data(), 64, 1), ST_OK);
    CHECK_EQ(f.s.end(2), ST_FAILED);
    CHECK(!f.s.active());
    CHECK(!f.s.succeeded());
}
