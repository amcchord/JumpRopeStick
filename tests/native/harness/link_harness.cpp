// =============================================================================
// End-to-end link harness: host <-> REAL bridge router <-> REAL robot link session
// =============================================================================
// Speaks the bridge's USB-serial protocol (COBS + CRC frames) on stdin/stdout,
// so host tools can be tested against the actual firmware logic without
// hardware:
//
//   host (python jrs) --stdin--> jrs::bridge::Router --"BLE"--> jrs::robot::LinkSession
//                     <-stdout-- (serial frames)      <--------- (notifications)
//
// Only the radio and the robot's physical control loop are faked: a FakeRobot
// (tests/native/robot_test_support.h) records commands, and this harness
// produces 100 Hz telemetry whose mode/flags follow ACTIONs and the arbiter.
// Exits when stdin closes. Built by tests/native/CMakeLists.txt as
// `jrs_link_harness`; used by tests/python/test_e2e_harness.py.
// =============================================================================
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <deque>
#include <vector>

#include "bridge_router.h"
#include "jrs/framing.h"
#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
#include "robot_link.h"
#include "robot_test_support.h"

using namespace jrs;
namespace tel = jrs::telemetry;

namespace {

uint32_t wallMs() {
    using namespace std::chrono;
    static const auto t0 = steady_clock::now();
    return (uint32_t)duration_cast<milliseconds>(steady_clock::now() - t0).count() + 1000;
}

// Robot whose mode reacts to ACTIONs like the firmware's state machines (coarsely).
class HarnessRobot : public rt::FakeRobot {
public:
    HarnessRobot() : rt::FakeRobot(6000, 256) {}
    uint8_t mode = tel::MODE_IDLE;

    uint8_t action(uint8_t a, float arg0, float arg1) override {
        rt::FakeRobot::action(a, arg0, arg1);
        switch (a) {
            case ACT_BALANCE_START:
                if (mode != tel::MODE_IDLE) return ST_NOT_ALLOWED;
                setMode(tel::MODE_ND_BALANCING);
                return ST_OK;
            case ACT_BALANCE_STOP:
                if (mode != tel::MODE_ND_BALANCING) return ST_NOT_ALLOWED;
                setMode(tel::MODE_IDLE);
                return ST_OK;
            case ACT_MOTORS_OFF:
                setMode(tel::MODE_IDLE);
                return ST_OK;
            default:
                return ST_OK;
        }
    }
    void fillStatus(StatusPayload& st) override {
        rt::FakeRobot::fillStatus(st);
        st.mode = arb.estopped() ? (uint8_t)tel::MODE_ESTOP : mode;
        st.gamepads = 0;
        st.motors = 2;
        st.loop_hz = 2800;
    }

    void setMode(uint8_t m) {
        if (m == mode) return;
        eventsRing.record(tel::EV_MODE_CHANGE, (float)mode, (float)m, now);
        mode = m;
    }

    // One 100 Hz control tick: lease bookkeeping + a telemetry sample.
    void tick(uint32_t t) {
        now = t;
        arb.tick(now, 500);
        if (arb.consumeInputLost() && mode != tel::MODE_IDLE) {
            setMode(tel::MODE_IDLE);  // lease loss aborts state machines, like a gamepad disconnect
        }
        if (arb.estopped() && mode != tel::MODE_IDLE) {
            setMode(tel::MODE_IDLE);
        }
        tel::Sample s{};
        s.t_ms = now;
        s.ctrl_dt_us = 10000;
        s.mode = arb.estopped() ? (uint8_t)tel::MODE_ESTOP : mode;
        s.input = arb.leaseHeld() ? (uint8_t)tel::INPUT_LINK : (uint8_t)tel::INPUT_NONE;
        uint16_t flags = tel::FLAG_LINK_CONNECTED | tel::FLAG_CAN_OK;
        if (arb.leaseHeld()) flags |= tel::FLAG_LINK_CONTROL;
        if (arb.estopped()) flags |= tel::FLAG_ESTOP;
        s.flags = flags;
        float tt = now / 1000.0f;
        if (mode == tel::MODE_ND_BALANCING) {
            s.pitch_rad = -1.5708f + 0.05f * std::sin(tt * 6.0f);
            s.bal_err_rad = -1.5708f - s.pitch_rad;
            s.bal_ramp = 0.5f;
        } else {
            s.pitch_rad = 0.01f * std::sin(tt);
        }
        s.arm_l_tgt_rad = armL;
        s.arm_r_tgt_rad = armR;
        s.drive_l = driveL;
        s.drive_r = driveR;
        s.vbus_v = 24.0f;
        telemRing.push(s);
    }
};

// Robot -> "BLE" -> bridge. Notifications are queued and delivered by the main
// loop, like the bridge's notification ring.
class RobotOut : public robot::LinkOutput {
public:
    std::deque<std::vector<uint8_t>> queue;
    size_t capacity = 48;
    size_t maxMessage() const override { return 514; }  // MTU 517 - 3
    size_t freeSlots() const override { return queue.size() >= capacity ? 0 : capacity - queue.size(); }
    bool send(const uint8_t* msg, size_t len) override {
        if (freeSlots() == 0 || len > maxMessage()) return false;
        queue.emplace_back(msg, msg + len);
        return true;
    }
    uint16_t linkMtu() const override { return 517; }
};

// Bridge platform: serial = stdout, BLE = in-process queue to the robot session.
class HarnessIo : public bridge::BridgeIo {
public:
    std::deque<std::vector<uint8_t>> toRobot;
    std::vector<uint8_t> outBuf;
    bool connected = true;

    void linkInfo(bridge::LinkInfo& out) override {
        out = bridge::LinkInfo();
        if (!connected) {
            out.state = BL_SCANNING;
            return;
        }
        out.state = BL_CONNECTED;
        out.mtu = 517;
        out.rssi = -48;
        const uint8_t addr[6] = {0x2B, 0x1A, 0x00, 0x11, 0x22, 0x33};
        memcpy(out.addr, addr, 6);
        copyFixedString(out.name, sizeof(out.name), "JRS-1A2B");
    }
    bridge::SendResult sendToRobot(const uint8_t* msg, size_t len) override {
        if (!connected) return bridge::SendResult::NotConnected;
        if (len > 514) return bridge::SendResult::TooLong;
        toRobot.emplace_back(msg, msg + len);
        return bridge::SendResult::Ok;
    }
    bool writeSerial(const uint8_t* frame, size_t len) override {
        outBuf.insert(outBuf.end(), frame, frame + len);
        return true;
    }
    uint8_t requestConnect(const char*) override { connected = true; return ST_OK; }
    uint8_t requestDisconnect() override { connected = false; return ST_OK; }
    uint8_t requestScan(uint16_t) override { return ST_BUSY; }
    uint32_t nowMs() override { return wallMs(); }

    bool flush() {
        size_t off = 0;
        while (off < outBuf.size()) {
            ssize_t n = ::write(STDOUT_FILENO, outBuf.data() + off, outBuf.size() - off);
            if (n < 0) {
                if (errno == EAGAIN || errno == EINTR) {
                    pollfd p{STDOUT_FILENO, POLLOUT, 0};
                    ::poll(&p, 1, 10);
                    continue;
                }
                return false;
            }
            off += (size_t)n;
        }
        outBuf.clear();
        return true;
    }
};

}  // namespace

int main() {
    HarnessRobot robot;
    RobotOut robotOut;
    robot::LinkSession session(robot, robotOut, robot::SRC_BLE, /*streaming=*/true);
    HarnessIo io;
    bridge::Router router(io);

    robot.now = wallMs();
    session.reset();
    router.sendUnsolicitedStatus();

    uint32_t nextTick = wallMs();
    uint32_t lastStatus = wallMs();
    uint8_t buf[4096];
    for (;;) {
        pollfd p{STDIN_FILENO, POLLIN, 0};
        int r = ::poll(&p, 1, 2);
        if (r > 0) {
            ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
            if (n <= 0) break;  // host closed the pipe
            router.onSerialBytes(buf, (size_t)n);
        } else if (r < 0 && errno != EINTR) {
            break;
        }

        uint32_t now = wallMs();
        while ((int32_t)(now - nextTick) >= 0) {
            robot.tick(nextTick);
            nextTick += 10;
        }
        robot.now = now;

        // Bridge -> robot (BLE writes), then robot pump, then robot -> bridge (notifications).
        while (!io.toRobot.empty()) {
            std::vector<uint8_t> m = std::move(io.toRobot.front());
            io.toRobot.pop_front();
            session.handle(m.data(), m.size());
        }
        session.pump();
        while (!robotOut.queue.empty()) {
            std::vector<uint8_t> m = std::move(robotOut.queue.front());
            robotOut.queue.pop_front();
            router.onRobotMessage(m.data(), m.size());
        }
        if (now - lastStatus >= 1000) {
            lastStatus = now;
            router.sendUnsolicitedStatus();
        }
        if (!io.flush()) break;
    }
    return 0;
}
