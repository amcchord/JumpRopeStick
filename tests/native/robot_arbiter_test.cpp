// Tests for the control lease / e-stop arbiter (main/core/robot_arbiter.*).
#include <vector>

#include "minitest.h"
#include "robot_arbiter.h"

using namespace jrs;
using namespace jrs::robot;

namespace {

struct Fixture {
    std::vector<EventEntry> store = std::vector<EventEntry>(64);
    EventRing ev;
    ControlArbiter arb;
    Fixture() {
        ev.init(store.data(), 64);
        arb.setEventRing(&ev);
    }
    std::vector<EventEntry> events() {
        std::vector<EventEntry> out(64);
        out.resize(ev.copySince(0, out.data(), 64));
        return out;
    }
};

}  // namespace

TEST(arbiter_take_refresh_expire) {
    Fixture f;
    CHECK(!f.arb.leaseHeld());
    CHECK_EQ(f.arb.motion(SRC_BLE, 1000, 2000), ST_OK);
    CHECK(f.arb.leaseHeld());
    CHECK_EQ(f.arb.owner(), SRC_BLE);
    uint32_t epoch = f.arb.leaseEpoch();

    f.arb.tick(1400, 500);
    CHECK(f.arb.leaseHeld());
    CHECK_EQ(f.arb.motion(SRC_BLE, 1450, 2000), ST_OK);  // refresh
    CHECK_EQ(f.arb.leaseEpoch(), epoch);                 // same lease
    f.arb.tick(1900, 500);
    CHECK(f.arb.leaseHeld());
    f.arb.tick(1951, 500);
    CHECK(!f.arb.leaseHeld());
    CHECK(f.arb.consumeInputLost());
    CHECK(!f.arb.consumeInputLost());  // pulse fires once
    CHECK_EQ(f.arb.consumeLeaseEnd(), LEASE_END_TIMEOUT);
    CHECK_EQ(f.arb.consumeLeaseEnd(), LEASE_END_NONE);

    auto evs = f.events();
    CHECK_EQ(evs.size(), (size_t)1);
    CHECK_EQ(evs[0].ev.code, (uint16_t)telemetry::EV_LEASE_TIMEOUT);
    CHECK_EQ(evs[0].ev.a, 501.0f);

    CHECK_EQ(f.arb.motion(SRC_BLE, 2000, 2000), ST_OK);
    CHECK(f.arb.leaseEpoch() != epoch);  // new lease
}

TEST(arbiter_other_source_is_busy_until_release) {
    Fixture f;
    CHECK_EQ(f.arb.motion(SRC_BLE, 0, 2000), ST_OK);
    CHECK_EQ(f.arb.motion(SRC_WIFI, 10, 2000), ST_BUSY);
    f.arb.release(SRC_WIFI, 20);  // not the owner: no effect
    CHECK(f.arb.leaseHeld());
    f.arb.release(SRC_BLE, 30);
    CHECK(!f.arb.leaseHeld());
    CHECK(f.arb.consumeInputLost());
    CHECK_EQ(f.arb.consumeLeaseEnd(), LEASE_END_RELEASE);
    CHECK_EQ(f.arb.motion(SRC_WIFI, 40, 2000), ST_OK);
    f.arb.sourceLost(SRC_WIFI, 50);
    CHECK(!f.arb.leaseHeld());
    CHECK(f.arb.consumeInputLost());
    CHECK_EQ(f.arb.consumeLeaseEnd(), LEASE_END_DISCONNECT);
}

TEST(arbiter_human_wins_and_holdoff) {
    Fixture f;
    CHECK_EQ(f.arb.motion(SRC_BLE, 1000, 2000), ST_OK);
    // stick activity alone does not revoke
    f.arb.humanInput(1010, false, true);
    CHECK(f.arb.leaseHeld());
    // a new button press does, without a disconnect pulse
    f.arb.humanInput(1020, true, true);
    CHECK(!f.arb.leaseHeld());
    CHECK(!f.arb.consumeInputLost());
    CHECK_EQ(f.arb.consumeLeaseEnd(), LEASE_END_HUMAN);
    // the link cannot retake while the human is active
    CHECK_EQ(f.arb.motion(SRC_BLE, 1100, 2000), ST_NOT_ALLOWED);
    f.arb.humanInput(2000, false, true);
    CHECK_EQ(f.arb.motion(SRC_BLE, 3999, 2000), ST_NOT_ALLOWED);
    CHECK_EQ(f.arb.motion(SRC_BLE, 4001, 2000), ST_OK);
    // holdoff 0 disables the rule
    Fixture g;
    g.arb.humanInput(100, true, true);
    CHECK_EQ(g.arb.motion(SRC_BLE, 100, 0), ST_OK);
}

TEST(arbiter_estop_latches_and_blocks) {
    Fixture f;
    CHECK_EQ(f.arb.motion(SRC_BLE, 0, 2000), ST_OK);
    f.arb.estop(1, 10);
    CHECK(f.arb.estopped());
    CHECK(!f.arb.leaseHeld());
    CHECK_EQ(f.arb.consumeLeaseEnd(), LEASE_END_ESTOP);
    CHECK_EQ(f.arb.motion(SRC_BLE, 20, 2000), ST_ESTOPPED);
    CHECK_EQ(f.arb.motion(SRC_WIFI, 20, 2000), ST_ESTOPPED);
    f.arb.estop(0, 30);  // idempotent: one event
    f.arb.tick(100000, 500);
    CHECK(f.arb.estopped());
    f.arb.clearEstop(40);
    CHECK(!f.arb.estopped());
    f.arb.clearEstop(50);
    CHECK_EQ(f.arb.motion(SRC_BLE, 60, 2000), ST_OK);

    auto evs = f.events();
    CHECK_EQ(evs.size(), (size_t)2);
    CHECK_EQ(evs[0].ev.code, (uint16_t)telemetry::EV_ESTOP);
    CHECK_EQ(evs[0].ev.a, 1.0f);
    CHECK_EQ(evs[1].ev.code, (uint16_t)telemetry::EV_ESTOP_CLEAR);
}

TEST(arbiter_estop_latch_counted_even_if_cleared_before_the_loop_looks) {
    Fixture f;
    CHECK(!f.arb.consumeEstopLatched());
    // ESTOP and CLEAR_ESTOP in the same poll (e.g. one /api/link body)
    f.arb.estop(0, 10);
    f.arb.clearEstop(11);
    CHECK(!f.arb.estopped());
    CHECK(f.arb.consumeEstopLatched());   // the loop still applies the stop
    CHECK(!f.arb.consumeEstopLatched());  // once
    CHECK_EQ(f.arb.estopCount(), 1u);
    // repeats while latched are one latch
    f.arb.estop(0, 20);
    f.arb.estop(1, 21);
    CHECK(f.arb.consumeEstopLatched());
    CHECK_EQ(f.arb.estopCount(), 2u);
}
