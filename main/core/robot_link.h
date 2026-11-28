// =============================================================================
// Link dispatcher (portable robot core, jrs::robot)
// =============================================================================
// Implements the robot side of docs/protocol.md section 3 for any transport:
//   * LinkSession::handle()  - one host->robot message, replies via LinkOutput
//   * LinkSession::pump()    - unsolicited traffic: live TELEM, 1 Hz STATUS,
//                              live EVENTs, LOG lines, and paced multi-message
//                              replies (DUMP, PARAM_LIST, EVENTS_GET)
// The robot is reached only through the abstract RobotApi, so the whole
// dispatcher runs in native tests against a fake robot.
//
// Threading: a session and the RobotApi it talks to are used from one thread
// (the robot's CPU1 control loop). Transports hand messages to that thread.
//
// Send policy (never blocks control):
//   * replies need one free output slot, else they are dropped
//   * paced jobs run while more than RESERVE_JOBS slots are free
//   * live telemetry/logs need more than RESERVE_LIVE free slots, otherwise
//     the samples are dropped and counted (StatusPayload::telem_dropped)
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
#include "robot_arbiter.h"
#include "robot_params.h"
#include "robot_telemetry.h"

namespace jrs {
namespace robot {

// Transport output for one session.
class LinkOutput {
public:
    virtual ~LinkOutput() = default;
    virtual size_t maxMessage() const = 0;  // largest message accepted now (0 = cannot send)
    virtual size_t freeSlots() const = 0;   // messages that can be queued now
    virtual bool send(const uint8_t* msg, size_t len) = 0;
    virtual uint16_t linkMtu() const = 0;   // ATT MTU reported in INFO (0 = not BLE)
};

// Everything the dispatcher needs from the robot.
class RobotApi {
public:
    virtual ~RobotApi() = default;

    virtual uint32_t nowMs() = 0;
    virtual ParamRegistry& params() = 0;
    virtual EventRing& events() = 0;
    virtual TelemetryRing& telemetry() = 0;
    virtual ControlArbiter& arbiter() = 0;

    virtual void fillInfo(InfoPayload& info) = 0;    // link_mtu is filled by the session
    virtual void fillStatus(StatusPayload& st) = 0;  // telem_dropped is filled by the session
    virtual bool otaActive() = 0;
    // "Motion idle": no state machine running, wheels within +-0.02, arm
    // velocities below ~0.3 rad/s. REBOOT and OTA_BEGIN require it.
    virtual bool motionIdle() = 0;
    virtual bool rebootPending() = 0;  // a reboot (e.g. after OTA_END) is scheduled

    // Motion inputs. Called only after the session obtained the lease.
    virtual void setVirtualGamepad(const GamepadPayload& g) = 0;
    virtual void setArmTarget(float left, float right) = 0;
    virtual void setDrive(float left, float right) = 0;

    // Robot actions: ACT_BALANCE_START, ACT_BALANCE_STOP, ACT_SELF_RIGHT,
    // ACT_ARMS_HOME, ACT_SET_ZERO (lease already held) and ACT_MOTORS_OFF.
    // Returns a jrs::Status.
    virtual uint8_t action(uint8_t action, float arg0, float arg1) = 0;

    virtual uint8_t paramStore(uint8_t op) = 0;  // ParamStoreOp -> Status
    // Called only after the session checked: no OTA, not e-stopped, motion idle.
    virtual void requestReboot(uint32_t delayMs) = 0;

    // OTA over the link (the robot serialises these with WiFi OTA).
    virtual uint8_t otaBegin(uint32_t size, const uint8_t sha256[32]) = 0;
    virtual uint8_t otaData(uint32_t offset, const uint8_t* data, size_t len, uint32_t* received) = 0;
    virtual uint8_t otaEnd() = 0;
    virtual void otaAbort() = 0;

    // Log forwarding (optional).
    virtual void setLogForwarding(bool enable) { (void)enable; }
    virtual bool popLog(LogPayload& hdr, char* text, size_t cap, size_t* len) {
        (void)hdr; (void)text; (void)cap; (void)len;
        return false;
    }
};

// Seqs 0xFF00-0xFFFF are reserved for messages the Core2 bridge originates
// (its on-screen E-STOP / clear, the GET_INFO after every connect).
constexpr uint16_t BRIDGE_SEQ_FIRST = 0xFF00;

// Apply a param change and record EV_PARAM_SET (text = name). Returns Status.
uint8_t setParamRecorded(RobotApi& robot, uint16_t id, float value, float* applied);

// Fill a PARAM_VALUE payload for `id` (returns false for unknown ids).
bool fillParamValue(const ParamRegistry& params, uint16_t id, ParamValuePayload& out);

class LinkSession {
public:
    static constexpr size_t RESERVE_LIVE = 4;
    static constexpr size_t RESERVE_JOBS = 2;
    static constexpr uint32_t STATUS_PERIOD_MS = 1000;
    static constexpr uint32_t TELEM_MAX_LATENCY_TICKS = 3;  // flush partial TELEM after 30 ms
    static constexpr int MAX_TELEM_MSGS_PER_PUMP = 4;
    static constexpr int MAX_JOB_MSGS_PER_PUMP = 8;
    static constexpr int MAX_EVENTS_PER_PUMP = 4;
    static constexpr int MAX_LOGS_PER_PUMP = 4;
    // While e-stopped, fire-and-forget motion commands are answered with
    // ACK(ST_ESTOPPED) at most this often per second (hosts use it to notice
    // the latch); further rejections in the same second are silent.
    static constexpr uint32_t MAX_ESTOP_ACKS_PER_S = 10;

    // `streaming` = transport supports unsolicited messages (BLE). The WiFi
    // /api/link session is request/response only.
    LinkSession(RobotApi& robot, LinkOutput& out, uint8_t source, bool streaming);

    void reset();  // new connection: streams off, jobs cancelled, cursors at "now"
    void handle(const uint8_t* msg, size_t len);
    void pump();      // everything (streaming sessions)
    void pumpJobs();  // paced replies only
    bool jobsPending() const { return _dump.active || _list.active || _evReplay.active; }
    void cancelJobs();

    bool streamEnabled() const { return _stream; }
    uint8_t divider() const { return _divider; }
    bool logsEnabled() const { return _logs; }
    uint32_t telemDropped() const { return _telemDropped; }
    uint32_t telemSent() const { return _telemSent; }
    uint8_t source() const { return _source; }

    // Samples that fit in one TELEM/DUMP_DATA message for the current MTU.
    size_t samplesPerMessage() const;

private:
    bool send(uint8_t type, uint8_t flags, uint16_t seq, const void* payload, size_t len,
              const void* tail = nullptr, size_t tailLen = 0);
    void ack(uint8_t forType, uint16_t seq, uint8_t status, int32_t value = 0, uint8_t extraFlags = 0);
    bool takeMotion(uint8_t forType, uint16_t seq);

    void onAction(const uint8_t* msg, size_t len, uint16_t seq);
    void onDump(const uint8_t* msg, size_t len, uint16_t seq);
    void onDumpCancel(uint16_t seq);
    void onSchemaGet(const uint8_t* msg, size_t len, uint16_t seq);

    void pumpStatus();
    void pumpLiveEvents();
    void pumpTelem();
    void pumpLogs();
    bool stepDump();
    bool stepParamList();
    bool stepEventReplay();
    void finishDump(uint8_t status, uint16_t seq);
    size_t packSamples(uint8_t* buf, size_t cap, uint32_t& next, uint32_t last, uint32_t step, size_t maxCount,
                       uint32_t* firstSent, uint32_t* lastSent, uint32_t* skipped);

    RobotApi& _robot;
    LinkOutput& _out;
    uint8_t _source;
    bool _streaming;

    // Live streams
    bool _stream = false;
    uint8_t _divider = 2;
    bool _logs = false;
    uint32_t _telemCursor = 0;  // last sample seq handled by the live stream
    uint32_t _telemDropped = 0;
    uint32_t _telemSent = 0;
    uint32_t _eventCursor = 0;  // last event index sent live
    uint32_t _lastStatusMs = 0;
    bool _statusSentOnce = false;
    uint16_t _txSeq = 0;        // seq for unsolicited messages
    uint32_t _estopAckWindowMs = 0;
    uint32_t _estopAcksInWindow = 0;

    struct DumpJob {
        bool active = false;
        uint16_t seq = 0;
        uint32_t next = 0;
        uint32_t last = 0;
        uint32_t count = 0;
        uint32_t firstSeq = 0;
        uint32_t lastSeq = 0;
    } _dump;

    struct ListJob {
        bool active = false;
        uint16_t seq = 0;
        uint16_t nextId = 0;
    } _list;

    struct EventReplayJob {
        bool active = false;
        uint16_t seq = 0;
        uint32_t cursor = 0;
        uint32_t last = 0;
        uint32_t sent = 0;
    } _evReplay;
};

}  // namespace robot
}  // namespace jrs
