// Tests for bridge/src/core/bridge_link_util and bridge_spsc_ring (target matching, backoff,
// rate meter, notification ring).
#include <atomic>
#include <cstring>
#include <string>
#include <thread>

#include "bridge_link_util.h"
#include "minitest.h"
#include "bridge_spsc_ring.h"

using namespace jrs::bridge;

TEST(jrs_device_detection_and_target_matching) {
    const uint8_t addr[6] = {0x2B, 0x1A, 0x33, 0x44, 0x55, 0x66};
    CHECK(isJrsDevice(true, ""));
    CHECK(isJrsDevice(false, "JRS-1A2B"));
    CHECK(!isJrsDevice(false, "jrs-1a2b"));  // advertised prefix is upper case
    CHECK(!isJrsDevice(false, "Xbox Controller"));
    CHECK(!isJrsDevice(false, nullptr));

    CHECK(matchesTarget("", true, "JRS-1A2B", addr));
    CHECK(matchesTarget(nullptr, false, "JRS-1A2B", addr));
    CHECK(!matchesTarget("", false, "Speaker", addr));
    CHECK(matchesTarget("jrs-1a2b", true, "JRS-1A2B", addr));
    CHECK(!matchesTarget("JRS-1A2C", true, "JRS-1A2B", addr));
    CHECK(!matchesTarget("JRS-1A", true, "JRS-1A2B", addr));  // exact, not prefix
    CHECK(matchesTarget("66:55:44:33:1a:2b", true, "", addr));
    CHECK(matchesTarget("66-55-44-33-1A-2B", true, "JRS-1A2B", addr));
    CHECK(!matchesTarget("66:55:44:33:1A:2C", true, "JRS-1A2B", addr));
    CHECK(!matchesTarget("66:55:44:33:1A:2B", false, "Speaker", addr));  // must still be a JRS robot
}

TEST(address_parse_and_format_roundtrip) {
    uint8_t a[6];
    CHECK(parseAddress("AA:BB:CC:DD:EE:0F", a));
    CHECK_EQ(a[0], 0x0F);
    CHECK_EQ(a[5], 0xAA);
    char s[18];
    formatAddress(a, s, sizeof(s));
    CHECK(std::string(s) == "AA:BB:CC:DD:EE:0F");
    CHECK(!parseAddress("AA:BB:CC:DD:EE", a));
    CHECK(!parseAddress("AA:BB:CC:DD:EE:GG", a));
    CHECK(!parseAddress("AABBCCDDEEFF12345", a));
    CHECK(!parseAddress(nullptr, a));
}

TEST(backoff_doubles_caps_and_resets) {
    Backoff b(250, 5000);
    CHECK_EQ(b.next(), 250u);
    CHECK_EQ(b.next(), 500u);
    CHECK_EQ(b.next(), 1000u);
    CHECK_EQ(b.next(), 2000u);
    CHECK_EQ(b.next(), 4000u);
    CHECK_EQ(b.next(), 5000u);
    CHECK_EQ(b.next(), 5000u);
    CHECK_EQ(b.failures(), 7u);
    b.reset();
    CHECK_EQ(b.failures(), 0u);
    CHECK_EQ(b.next(), 250u);
}

TEST(rate_meter_counts_per_second) {
    RateMeter r;
    r.update(0, 0);
    r.update(50, 500);  // window not complete yet
    CHECK_NEAR(r.perSecond(), 0.0, 1e-6);
    r.update(100, 1000);
    CHECK_NEAR(r.perSecond(), 100.0, 1e-3);
    r.update(130, 3000);
    CHECK_NEAR(r.perSecond(), 15.0, 1e-3);
    // Wraps of the millisecond clock are fine.
    RateMeter w;
    w.update(10, 0xFFFFFF00u);
    w.update(20, 0x00000400u);  // 1280 ms later
    CHECK_NEAR(w.perSecond(), 10.0 * 1000.0 / 1280.0, 1e-3);
}

TEST(uptime_formatting) {
    char s[24];
    formatUptime(0, s, sizeof(s));
    CHECK(std::string(s) == "0:00:00");
    formatUptime((3600 + 23 * 60 + 45) * 1000u + 999, s, sizeof(s));
    CHECK(std::string(s) == "1:23:45");
    formatUptime((2 * 86400 + 3 * 3600 + 4 * 60 + 5) * 1000u, s, sizeof(s));
    CHECK(std::string(s) == "2d 03:04:05");
}

TEST(spsc_ring_fifo_full_and_oversize) {
    SpscMessageRing<4, 16> r;
    uint8_t buf[16];
    CHECK(r.empty());
    for (uint8_t i = 1; i <= 4; i++) {
        uint8_t m[3] = {i, (uint8_t)(i * 2), 0};
        CHECK(r.push(m, i <= 2 ? 2 : 3));
    }
    uint8_t m5[1] = {5};
    CHECK(!r.push(m5, 1));  // full
    CHECK_EQ(r.overflows(), 1u);
    CHECK_EQ(r.size(), 4u);
    CHECK_EQ(r.highWater(), 4u);

    size_t n;
    const uint8_t* f = r.front(n);
    CHECK(f != nullptr);
    CHECK_EQ(n, 2u);
    CHECK_EQ(f[0], 1);
    r.pop();
    CHECK_EQ(r.pop(buf, sizeof(buf)), 2u);
    CHECK_EQ(buf[0], 2);
    CHECK_EQ(r.pop(buf, sizeof(buf)), 3u);
    CHECK_EQ(buf[0], 3);

    // Wrap-around keeps order.
    uint8_t a[1] = {0xA1}, b[1] = {0xB2};
    CHECK(r.push(a, 1));
    CHECK(r.push(b, 1));
    CHECK_EQ(r.pop(buf, sizeof(buf)), 3u);
    CHECK_EQ(buf[0], 4);
    CHECK_EQ(r.pop(buf, sizeof(buf)), 1u);
    CHECK_EQ(buf[0], 0xA1);
    CHECK_EQ(r.pop(buf, sizeof(buf)), 1u);
    CHECK_EQ(buf[0], 0xB2);
    CHECK_EQ(r.pop(buf, sizeof(buf)), 0u);
    r.pop();  // pop on empty is harmless
    CHECK(r.empty());

    uint8_t big[17] = {};
    CHECK(!r.push(big, sizeof(big)));
    CHECK(!r.push(big, 0));
    CHECK_EQ(r.rejected(), 2u);
}

TEST(spsc_ring_threaded_stress_preserves_order_and_content) {
    static SpscMessageRing<64, 512> ring;  // device-sized
    constexpr uint32_t N = 200000;
    std::atomic<uint32_t> pushedOk{0};
    std::thread producer([&] {
        uint8_t m[512];
        for (uint32_t i = 0; i < N; i++) {
            size_t len = 4 + (i % 509);
            memcpy(m, &i, 4);
            for (size_t k = 4; k < len; k++) m[k] = (uint8_t)(i + k);
            while (!ring.push(m, len)) {
                std::this_thread::yield();
            }
            pushedOk++;
        }
    });
    uint32_t expect = 0;
    bool ok = true;
    while (expect < N) {
        size_t len;
        const uint8_t* p = ring.front(len);
        if (!p) {
            std::this_thread::yield();
            continue;
        }
        uint32_t got;
        memcpy(&got, p, 4);
        if (got != expect || len != 4 + (expect % 509)) ok = false;
        for (size_t k = 4; k < len && ok; k++) {
            if (p[k] != (uint8_t)(expect + k)) ok = false;
        }
        ring.pop();
        expect++;
    }
    producer.join();
    CHECK(ok);
    CHECK_EQ(pushedOk.load(), N);
    CHECK(ring.empty());
    CHECK(ring.highWater() <= 64u);
}
