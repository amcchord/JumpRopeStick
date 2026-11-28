// Tests for the SPSC message queue (main/core/robot_msg_queue.*).
#include <atomic>
#include <thread>
#include <vector>

#include "minitest.h"
#include "robot_msg_queue.h"

using namespace jrs::robot;

TEST(msgq_init_validation) {
    MsgQueue q;
    CHECK(!q.ready());
    CHECK(!q.init(nullptr, 4, 16));
    std::vector<uint8_t> buf(MsgQueue::storageBytes(4, 16));
    CHECK(!q.init(buf.data(), 0, 16));
    CHECK(q.init(buf.data(), 4, 16));
    CHECK(q.ready());
    CHECK_EQ(q.capacity(), 4);
    CHECK_EQ(q.freeSlots(), 4);
    uint8_t x = 1;
    MsgQueue uninit;
    CHECK(!uninit.push(&x, 1));
    CHECK_EQ(uninit.freeSlots(), 0);
}

TEST(msgq_fifo_full_and_oversize) {
    std::vector<uint8_t> buf(MsgQueue::storageBytes(3, 8));
    MsgQueue q;
    q.init(buf.data(), 3, 8);
    uint8_t a[9] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
    CHECK(q.push(a, 3));
    CHECK(q.push(a + 1, 8));
    CHECK(!q.push(a, 9));  // larger than a slot
    CHECK(!q.push(a, 0));  // empty
    CHECK(q.push(a + 2, 1));
    CHECK(!q.push(a, 1));  // full
    CHECK_EQ(q.used(), 3);
    CHECK_EQ(q.freeSlots(), 0);
    CHECK_EQ(q.dropped(), 3u);

    size_t len = 0;
    const uint8_t* f = q.front(&len);
    CHECK(f != nullptr);
    CHECK_EQ(len, (size_t)3);
    CHECK_EQ(f[0], 1);
    q.popFront();

    uint8_t out[16];
    CHECK_EQ(q.pop(out, sizeof(out)), (size_t)8);
    CHECK_EQ(out[0], 2);
    CHECK_EQ(out[7], 9);
    // too-small output buffer discards the message
    CHECK_EQ(q.pop(out, 0), (size_t)0);
    CHECK_EQ(q.used(), 0);
    CHECK(q.front(&len) == nullptr);
    CHECK_EQ(len, (size_t)0);

    // wraps around many times
    for (int i = 0; i < 50; i++) {
        uint8_t v = (uint8_t)i;
        CHECK(q.push(&v, 1));
        CHECK_EQ(q.pop(out, sizeof(out)), (size_t)1);
        CHECK_EQ(out[0], (uint8_t)i);
    }
    q.push(a, 2);
    q.push(a, 2);
    q.clear();
    CHECK_EQ(q.used(), 0);
}

TEST(msgq_spsc_threads_preserve_order_and_content) {
    std::vector<uint8_t> buf(MsgQueue::storageBytes(16, 64));
    MsgQueue q;
    q.init(buf.data(), 16, 64);
    const uint32_t N = 50000;
    std::atomic<int> errors{0};
    std::thread prod([&] {
        for (uint32_t i = 0; i < N;) {
            uint8_t m[64];
            size_t len = 4 + (i % 60);
            memcpy(m, &i, 4);
            for (size_t k = 4; k < len; k++) m[k] = (uint8_t)(i + k);
            if (q.push(m, len)) i++;
        }
    });
    std::thread cons([&] {
        uint32_t expect = 0;
        while (expect < N) {
            size_t len = 0;
            const uint8_t* m = q.front(&len);
            if (!m) continue;
            uint32_t v;
            memcpy(&v, m, 4);
            if (v != expect || len != 4 + (expect % 60)) errors++;
            for (size_t k = 4; k < len; k++)
                if (m[k] != (uint8_t)(expect + k)) errors++;
            q.popFront();
            expect++;
        }
    });
    prod.join();
    cons.join();
    CHECK_EQ(errors.load(), 0);
    CHECK_EQ(q.pushed(), N);
}
