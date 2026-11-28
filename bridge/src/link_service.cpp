#include "link_service.h"

#include <Arduino.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <string.h>

#include "config.h"
#include "core/bridge_estop_controller.h"
#include "core/bridge_telemetry_peek.h"
#include "jrs/telemetry_schema.h"

using jrs::bridge::EstopController;
using jrs::bridge::LinkInfo;
using jrs::bridge::Router;
using jrs::bridge::SendResult;

namespace linksvc {

namespace {

constexpr const char* TAG = "Link";
constexpr float kRadToDeg = 57.2957795f;

// BridgeIo backed by blelink + HardwareSerial (UART0 via the Core2's USB-UART).
class PlatformIo : public jrs::bridge::BridgeIo {
public:
    void linkInfo(LinkInfo& out) override { blelink::linkInfo(out); }
    SendResult sendToRobot(const uint8_t* msg, size_t len) override { return blelink::write(msg, len); }
    bool writeSerial(const uint8_t* frame, size_t len) override {
        // Whole frames only. The margin covers the UART driver's ring-buffer item
        // header so Serial.write() does not block waiting for space.
        if ((size_t)Serial.availableForWrite() < len + 32) {
            return false;
        }
        return Serial.write(frame, len) == len;
    }
    uint8_t requestConnect(const char* filter) override { return blelink::requestConnect(filter); }
    uint8_t requestDisconnect() override { return blelink::requestDisconnect(); }
    uint8_t requestScan(uint16_t seq) override { return blelink::requestScan(seq); }
    uint32_t nowMs() override { return millis(); }
};

PlatformIo s_io;
Router s_router(s_io);
EstopController s_estop;

QueueHandle_t s_uiQueue = nullptr;
SemaphoreHandle_t s_snapMutex = nullptr;
Snapshot s_shared;      // guarded by s_snapMutex
bool s_sharedValid = false;
Snapshot s_build;       // link task only
uint32_t s_hostBytes = 0;
bool s_infoLogged = false;

uint8_t s_logLevel[LOG_LINES];
char s_log[LOG_LINES][diag::LINE_LEN];
uint8_t s_logCount = 0;

void rememberLog(const diag::Line& line) {
    if (s_logCount == LOG_LINES) {
        memmove(s_log[0], s_log[1], sizeof(s_log[0]) * (LOG_LINES - 1));
        memmove(&s_logLevel[0], &s_logLevel[1], LOG_LINES - 1);
        s_logCount--;
    }
    memcpy(s_log[s_logCount], line.text, sizeof(line.text));
    s_logLevel[s_logCount] = line.level;
    s_logCount++;
}

bool connected() {
    LinkInfo li;
    blelink::linkInfo(li);
    return li.state == jrs::BL_CONNECTED;
}

const char* outcomeText(EstopController::Outcome o) {
    switch (o) {
        case EstopController::Outcome::EstopConfirmed: return "E-STOP confirmed by robot";
        case EstopController::Outcome::ClearConfirmed: return "e-stop cleared";
        case EstopController::Outcome::ClearRejected: return "clear rejected by robot";
        case EstopController::Outcome::ClearTimedOut: return "clear: no answer from robot";
        case EstopController::Outcome::ClearNoLink: return "clear: no robot link (not sent)";
        default: return "";
    }
}

void handleUiCommands(uint32_t now) {
    UiCommand c;
    while (xQueueReceive(s_uiQueue, &c, 0) == pdTRUE) {
        switch (c) {
            case UiCommand::Estop:
                s_estop.pressEstop(now);
                DLOG_W("Estop", "E-STOP pressed on bridge%s", connected() ? "" : " (no link: pending)");
                break;
            case UiCommand::ClearEstop:
                s_estop.requestClear(now, connected());
                DLOG_I("Estop", "clear e-stop requested on bridge");
                break;
            case UiCommand::Reconnect:
                blelink::requestReconnect();
                break;
        }
    }
}

void runEstop(uint32_t now) {
    const uint8_t act = s_estop.poll(now, connected(), s_router.peek());
    if (act != jrs::ACT_NONE) {
        uint16_t seq = 0;
        const SendResult r = s_router.sendAction(act, &seq);
        s_estop.onSent(act, seq, r == SendResult::Ok, now);
        if (r == SendResult::Ok && s_estop.attempts() == 1) {
            DLOG_I("Estop", "%s sent (seq 0x%04X)", act == jrs::ACT_ESTOP ? "ACT_ESTOP" : "ACT_CLEAR_ESTOP",
                   (unsigned)seq);
        }
    }
    const EstopController::Outcome o = s_estop.takeOutcome();
    if (o != EstopController::Outcome::None) {
        if (s_estop.lastRejectStatus()) {
            DLOG_W("Estop", "%s (status %u)", outcomeText(o), (unsigned)s_estop.lastRejectStatus());
        } else {
            DLOG_I("Estop", "%s", outcomeText(o));
        }
    }
}

void pumpSerial() {
    static uint8_t buf[512];
    for (int guard = 0; guard < 16; guard++) {
        const int avail = Serial.available();
        if (avail <= 0) {
            return;
        }
        const size_t n = Serial.read(buf, (size_t)avail < sizeof(buf) ? (size_t)avail : sizeof(buf));
        if (n == 0) {
            return;
        }
        s_hostBytes += n;
        s_router.onSerialBytes(buf, n);
    }
}

void pumpNotifications() {
    blelink::NotifyRing& ring = blelink::notifications();
    for (int guard = 0; guard < 64; guard++) {
        size_t len;
        const uint8_t* m = ring.front(len);
        if (!m) {
            return;
        }
        s_router.onRobotMessage(m, len);
        ring.pop();
    }
}

void pumpBleEvents() {
    blelink::Event ev;
    while (blelink::popEvent(ev)) {
        switch (ev.type) {
            case blelink::EventType::ScanResult:
                ev.name[sizeof(ev.name) - 1] = '\0';
                s_router.sendScanResult(ev.seq, ev.addr, ev.rssi, ev.name);
                break;
            case blelink::EventType::ScanDone:
                s_router.sendScanDone(ev.seq, ev.status, ev.count);
                break;
            case blelink::EventType::LinkUp:
                s_router.sendUnsolicitedStatus();  // tell the host right away
                // Learn the robot's firmware / schema for the screen. The INFO reply
                // (seq >= 0xFF00) is forwarded to the host like any robot message.
                s_router.sendToRobotLocal(jrs::MSG_GET_INFO, nullptr, 0);
                s_infoLogged = false;
                break;
            case blelink::EventType::LinkDown:
                s_router.onLinkDown();
                s_router.sendUnsolicitedStatus();
                break;
        }
    }
}

void pumpLogs() {
    diag::Line line;
    for (int guard = 0; guard < 8 && diag::pop(line); guard++) {
        line.text[sizeof(line.text) - 1] = '\0';
        s_router.sendLog(line.level, line.tMs, line.text);
        rememberLog(line);
    }
}

void logRobotInfoOnce() {
    const jrs::bridge::RobotView& v = s_router.peek().view();
    if (s_infoLogged || !v.infoValid) {
        return;
    }
    s_infoLogged = true;
    DLOG_I(TAG, "robot %s fw %s protocol v%u schema %08lX", v.name, v.fwVersion, (unsigned)v.protocolVersion,
           (unsigned long)v.schemaHash);
    if (v.protocolVersion != jrs::PROTOCOL_VERSION) {
        DLOG_W(TAG, "robot protocol v%u != bridge v%u", (unsigned)v.protocolVersion, (unsigned)jrs::PROTOCOL_VERSION);
    }
    if (v.schemaMismatch) {
        DLOG_W(TAG, "telemetry schema %08lX != bridge %08lX: screen ignores TELEM samples",
               (unsigned long)v.schemaHash, (unsigned long)jrs::telemetry::SCHEMA_HASH);
    }
}

// Platform-side drops (notification ring) feed the router's `dropped` total.
void accountExternalDrops() {
    static uint32_t seen = 0;
    const blelink::NotifyRing& ring = blelink::notifications();
    const uint32_t total = ring.overflows() + ring.rejected();
    if (total != seen) {
        s_router.addExternalDrops(total - seen);
        seen = total;
    }
}

void logDropsPeriodically(uint32_t now) {
    static uint32_t lastMs = 0;
    static jrs::bridge::RouterCounters last;
    if (now - lastMs < cfg::DROP_LOG_PERIOD_MS) {
        return;
    }
    lastMs = now;
    const jrs::bridge::RouterCounters& c = s_router.counters();
    // Not-connected drops are already answered with BRIDGE_ACK; don't log them.
    const uint32_t interesting = (c.dropped - c.drop_not_connected) - (last.dropped - last.drop_not_connected);
    if (interesting > 0) {
        DLOG_W(TAG, "dropped %lu in %lus: busy %lu, too long %lu, serial full %lu, ring %lu, bad type %lu, bad robot %lu",
               (unsigned long)interesting, (unsigned long)(cfg::DROP_LOG_PERIOD_MS / 1000),
               (unsigned long)(c.drop_busy - last.drop_busy), (unsigned long)(c.drop_too_long - last.drop_too_long),
               (unsigned long)(c.drop_serial_full - last.drop_serial_full),
               (unsigned long)(c.drop_external - last.drop_external),
               (unsigned long)(c.drop_bad_type - last.drop_bad_type),
               (unsigned long)(c.drop_bad_robot - last.drop_bad_robot));
    }
    last = c;
}

void publishSnapshot(uint32_t now) {
    Snapshot& s = s_build;
    memset(&s, 0, sizeof(s));
    s.nowMs = now;
    blelink::linkInfo(s.link);
    blelink::stats(s.ble);
    s.counters = s_router.counters();
    s.crcErrors = s_router.crcErrors();
    s.hostBytes = s_hostBytes;

    const jrs::bridge::TelemetryPeek& p = s_router.peek();
    const jrs::bridge::RobotView& v = p.view();
    s.modeKnown = p.mode(now, s.mode);
    s.telemFresh = p.telemFresh(now);
    s.pitchDeg = v.pitchRad * kRadToDeg;
    s.vbusV = v.vbusV;
    s.flags = v.flags;
    s.estopReported = p.estopActive(now);
    s.leaseHeld = p.leaseHeld(now);
    s.statusFresh = p.statusFresh(now);
    s.gamepads = v.status.gamepads;
    s.motors = v.status.motors;
    s.loopHz = v.status.loop_hz;
    s.telemDropped = v.status.telem_dropped;
    s.infoValid = v.infoValid;
    s.schemaMismatch = v.schemaMismatch;
    strncpy(s.robotFw, v.fwVersion, sizeof(s.robotFw) - 1);

    s.estopState = (uint8_t)s_estop.state();
    s.estopOutcome = (uint8_t)s_estop.lastOutcome();
    s.estopOutcomeMs = s_estop.lastOutcomeMs();
    s.estopRejectStatus = s_estop.lastRejectStatus();
    s.estopSent = s_estop.sentCount();

    s.hostSeen = s_router.hostSeen();
    s.lastHostMs = s_router.lastHostFrameMs();

    s.logCount = s_logCount;
    memcpy(s.logLevel, s_logLevel, sizeof(s.logLevel));
    memcpy(s.logText, s_log, sizeof(s.logText));
    s.logDropped = diag::droppedLines();

    if (xSemaphoreTake(s_snapMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        memcpy(&s_shared, &s, sizeof(s));
        s_sharedValid = true;
        xSemaphoreGive(s_snapMutex);
    }
}

void linkTask(void*) {
    s_router.setObserver(&s_estop);
    uint32_t lastStatusMs = millis() - cfg::STATUS_PERIOD_MS;
    uint32_t lastSnapMs = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, 1);  // BLE notification or 1 ms tick
        uint32_t now = millis();

        handleUiCommands(now);  // e-stop first
        runEstop(now);
        pumpSerial();
        pumpNotifications();
        pumpBleEvents();
        logRobotInfoOnce();
        pumpLogs();
        accountExternalDrops();

        now = millis();
        if (now - lastStatusMs >= cfg::STATUS_PERIOD_MS) {
            lastStatusMs = now;
            s_router.sendUnsolicitedStatus();
        }
        logDropsPeriodically(now);
        if (now - lastSnapMs >= cfg::SNAPSHOT_PERIOD_MS) {
            lastSnapMs = now;
            publishSnapshot(now);
        }
    }
}

}  // namespace

void begin() {
    s_uiQueue = xQueueCreate(8, sizeof(UiCommand));
    s_snapMutex = xSemaphoreCreateMutex();
    TaskHandle_t task = nullptr;
    xTaskCreatePinnedToCore(linkTask, "link", cfg::LINK_TASK_STACK, nullptr, cfg::LINK_TASK_PRIO, &task, cfg::APP_CORE);
    blelink::setConsumerTask(task);
}

void post(UiCommand c) {
    if (s_uiQueue) {
        xQueueSend(s_uiQueue, &c, 0);
    }
}

bool snapshot(Snapshot& out) {
    if (!s_snapMutex || xSemaphoreTake(s_snapMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        return false;
    }
    const bool ok = s_sharedValid;
    if (ok) {
        memcpy(&out, &s_shared, sizeof(out));
    }
    xSemaphoreGive(s_snapMutex);
    return ok;
}

}  // namespace linksvc
