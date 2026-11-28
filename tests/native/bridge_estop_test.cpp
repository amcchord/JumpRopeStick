// Tests for bridge/src/core/bridge_estop_controller (Core2 E-STOP / CLEAR button delivery).
#include "bridge_test_support.h"
#include "bridge_estop_controller.h"
#include "minitest.h"

using namespace jrs;
using namespace jrs::bridge;
using bt::Bytes;

namespace {

// Router + controller wired as on the device.
struct Rig {
    bt::FakeIo io;
    Router router{io};
    EstopController estop;
    Rig() { router.setObserver(&estop); }

    // One link-loop iteration. Returns the action sent (ACT_NONE if none).
    uint8_t step() {
        const bool connected = io.link.state == BL_CONNECTED;
        uint8_t act = estop.poll(io.now, connected, router.peek());
        if (act != ACT_NONE) {
            uint16_t seq = 0;
            bool ok = router.sendAction(act, &seq) == SendResult::Ok;
            estop.onSent(act, seq, ok, io.now);
        }
        return act;
    }
    uint16_t lastSentSeq() const { return bt::header(io.toRobot.back()).seq; }
    void robot(const Bytes& m) { router.onRobotMessage(m.data(), m.size()); }
};

}  // namespace

TEST(estop_is_sent_immediately_and_retried_until_acked) {
    Rig r;
    r.io.setConnected();
    r.estop.pressEstop(r.io.now);
    CHECK(r.estop.estopPending());
    CHECK_EQ(r.step(), ACT_ESTOP);
    CHECK_EQ(r.io.toRobot.size(), 1u);
    CHECK_EQ(bt::payload<ActionPayload>(r.io.toRobot[0]).action, ACT_ESTOP);

    r.io.now += 100;
    CHECK_EQ(r.step(), ACT_NONE);  // not due yet
    r.io.now += ESTOP_RETRY_MS;
    CHECK_EQ(r.step(), ACT_ESTOP);  // retry
    CHECK_EQ(r.io.toRobot.size(), 2u);
    uint16_t first = bt::header(r.io.toRobot[0]).seq;

    // Ack for an unrelated seq / a host seq / another type is ignored.
    r.robot(bt::ackMessage(0x0001, MSG_ACTION, ST_OK));
    r.robot(bt::ackMessage(first, MSG_PARAM_SET, ST_OK));
    CHECK(r.estop.estopPending());

    // An ACK for the *first* attempt confirms as well.
    r.robot(bt::ackMessage(first, MSG_ACTION, ST_OK));
    CHECK(!r.estop.estopPending());
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::EstopConfirmed);
    CHECK(r.estop.takeOutcome() == EstopController::Outcome::EstopConfirmed);
    CHECK(r.estop.takeOutcome() == EstopController::Outcome::None);
    r.io.now += 1000;
    CHECK_EQ(r.step(), ACT_NONE);
    CHECK_EQ(r.estop.sentCount(), 2u);
}

TEST(estop_without_link_stays_pending_until_connect) {
    Rig r;
    r.estop.pressEstop(r.io.now);
    for (int i = 0; i < 5; i++) {
        r.io.now += 300;
        CHECK_EQ(r.step(), ACT_NONE);
    }
    CHECK(r.io.toRobot.empty());
    CHECK(r.estop.estopPending());

    r.io.setConnected();
    CHECK_EQ(r.step(), ACT_ESTOP);
    r.robot(bt::ackMessage(r.lastSentSeq(), MSG_ACTION, ST_OK));
    CHECK(r.estop.state() == EstopController::State::Idle);
}

TEST(estop_confirmed_by_robot_state_report) {
    Rig r;
    r.io.setConnected();
    // A STATUS from *before* the press does not count.
    r.robot(bt::statusMessage(telemetry::MODE_ESTOP));
    r.io.now += 10;
    r.estop.pressEstop(r.io.now);
    CHECK_EQ(r.step(), ACT_ESTOP);
    CHECK(r.estop.estopPending());
    r.io.now += 50;
    r.robot(bt::statusMessage(telemetry::MODE_ESTOP));
    CHECK_EQ(r.step(), ACT_NONE);
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::EstopConfirmed);
}

TEST(estop_rejection_keeps_retrying) {
    Rig r;
    r.io.setConnected();
    r.estop.pressEstop(r.io.now);
    r.step();
    r.robot(bt::ackMessage(r.lastSentSeq(), MSG_ACTION, ST_UNKNOWN_TYPE));
    CHECK(r.estop.estopPending());
    CHECK_EQ(r.estop.lastRejectStatus(), ST_UNKNOWN_TYPE);
    r.io.now += ESTOP_RETRY_MS;
    CHECK_EQ(r.step(), ACT_ESTOP);
}

TEST(estop_busy_stack_retries_quickly) {
    Rig r;
    r.io.setConnected();
    r.io.sendResult = SendResult::Busy;
    r.estop.pressEstop(r.io.now);
    CHECK_EQ(r.step(), ACT_ESTOP);
    CHECK_EQ(r.estop.sentCount(), 0u);
    r.io.sendResult = SendResult::Ok;
    r.io.now += 25;
    CHECK_EQ(r.step(), ACT_ESTOP);
    CHECK_EQ(r.estop.sentCount(), 1u);
}

TEST(clear_is_sent_only_while_connected) {
    Rig r;
    // Pending e-stop with no link + clear => both cancelled, nothing ever sent.
    r.estop.pressEstop(r.io.now);
    r.estop.requestClear(r.io.now, false);
    CHECK(r.estop.state() == EstopController::State::Idle);
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::ClearNoLink);
    r.io.setConnected();
    r.io.now += 1000;
    CHECK_EQ(r.step(), ACT_NONE);
    CHECK(r.io.toRobot.empty());

    // Connected clear: sent, acked.
    r.estop.requestClear(r.io.now, true);
    CHECK_EQ(r.step(), ACT_CLEAR_ESTOP);
    CHECK_EQ(bt::payload<ActionPayload>(r.io.toRobot[0]).action, ACT_CLEAR_ESTOP);
    r.robot(bt::ackMessage(r.lastSentSeq(), MSG_ACTION, ST_OK));
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::ClearConfirmed);

    // Link drops while a clear is pending => abandoned (never sent late).
    r.estop.requestClear(r.io.now, true);
    r.io.link.state = BL_SCANNING;
    CHECK_EQ(r.step(), ACT_NONE);
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::ClearNoLink);
    r.io.setConnected();
    r.io.now += 1000;
    CHECK_EQ(r.step(), ACT_NONE);
    CHECK_EQ(r.io.toRobot.size(), 1u);
}

TEST(clear_times_out_or_is_rejected_or_confirmed_by_state) {
    Rig r;
    r.io.setConnected();
    r.estop.requestClear(r.io.now, true);
    for (int i = 0; i < CLEAR_MAX_ATTEMPTS; i++) {
        CHECK_EQ(r.step(), ACT_CLEAR_ESTOP);
        r.io.now += CLEAR_RETRY_MS;
    }
    CHECK_EQ(r.step(), ACT_NONE);
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::ClearTimedOut);
    CHECK_EQ(r.io.toRobot.size(), (size_t)CLEAR_MAX_ATTEMPTS);

    r.estop.requestClear(r.io.now, true);
    r.step();
    r.robot(bt::ackMessage(r.lastSentSeq(), MSG_ACTION, ST_NOT_ALLOWED));
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::ClearRejected);
    CHECK_EQ(r.estop.lastRejectStatus(), ST_NOT_ALLOWED);

    r.estop.requestClear(r.io.now, true);
    r.step();
    r.io.now += 20;
    r.robot(bt::statusMessage(telemetry::MODE_IDLE));
    CHECK_EQ(r.step(), ACT_NONE);
    CHECK(r.estop.lastOutcome() == EstopController::Outcome::ClearConfirmed);
}

TEST(estop_press_overrides_pending_clear) {
    Rig r;
    r.io.setConnected();
    r.estop.requestClear(r.io.now, true);
    CHECK_EQ(r.step(), ACT_CLEAR_ESTOP);
    uint16_t clearSeq = r.lastSentSeq();
    r.estop.pressEstop(r.io.now);
    CHECK_EQ(r.step(), ACT_ESTOP);
    // A late ACK for the clear must not end the e-stop request.
    r.robot(bt::ackMessage(clearSeq, MSG_ACTION, ST_OK));
    CHECK(r.estop.estopPending());
}
