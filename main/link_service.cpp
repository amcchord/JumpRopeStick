// =============================================================================
// Link Service - Implementation
// =============================================================================

#include "link_service.h"
#include "config.h"
#include "debug_log.h"
#include "ble_link.h"
#include "controller_manager.h"
#include "motor_manager.h"
#include "wifi_manager.h"
#include "loop_stats.h"
#include "ota_manager.h"
#include "robot_control.h"
#include "robot_platform.h"

#include "jrs/telemetry_schema.h"
#include "robot_link.h"
#include "robot_msg_queue.h"
#include "robot_ota.h"
#include "robot_util.h"

#include <esp_app_desc.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

using namespace jrs;
using namespace jrs::robot;

static const char* TAG = "Link";

extern MotorManager g_motorManager;
extern WiFiManager g_wifiManager;

// ---------------------------------------------------------------------------
// INFO / STATUS
// ---------------------------------------------------------------------------

void linkFillInfo(InfoPayload& info) {
    memset(&info, 0, sizeof(info));
    info.protocol_version = PROTOCOL_VERSION;
    info.sample_size = (uint16_t)telemetry::SAMPLE_SIZE;
    info.schema_hash = telemetry::SCHEMA_HASH;
    info.sample_rate_hz = (uint16_t)telemetry::SAMPLE_RATE_HZ;
    info.param_count = ParamRegistry::count();
    info.ring_capacity = g_telemetry.capacity();
    info.ring_oldest_seq = g_telemetry.oldestSeq();
    info.ring_newest_seq = g_telemetry.newestSeq();
    info.uptime_ms = (uint32_t)millis();
    info.reset_reason = (uint8_t)esp_reset_reason();
    info.ota_state = otaInfoState();
    const esp_app_desc_t* desc = esp_app_get_description();
    copyFixedString(info.fw_version, sizeof(info.fw_version), desc->version);
    formatBuildDate(desc->date, info.build_date, sizeof(info.build_date));
    copyFixedString(info.name, sizeof(info.name), bleLinkName());
}

void linkFillStatus(StatusPayload& st) {
    memset(&st, 0, sizeof(st));
    st.t_ms = (uint32_t)millis();
    st.free_heap = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    st.min_free_heap = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    st.free_psram = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    st.wifi_ip = g_wifiManager.getIPv4();
    st.wifi_rssi = (int8_t)g_wifiManager.getRSSI();
    st.wifi_state = g_wifiManager.getStateCode();
    st.gamepads = (uint8_t)g_controllerManager.getConnectedCount();
    st.motors = (uint8_t)g_motorManager.getMotorCount();
    st.loop_hz = loopStatsHz();
    st.mode = robotMode();
    st.lease = g_arbiter.leaseHeld() ? 1 : 0;
}

// ---------------------------------------------------------------------------
// Log forwarding (any task -> queue -> BLE session on CPU1)
// ---------------------------------------------------------------------------

static const uint16_t LOG_SLOT_SIZE = sizeof(LogPayload) + 150;
static const uint16_t LOG_SLOTS = 24;
static MsgQueue s_logQ;
static PortMuxLock s_logLock;  // several producer tasks
static volatile bool s_logForwarding = false;

static void logHook(int level, const char* tag, const char* message) {
    if (!s_logForwarding || !s_logQ.ready()) {
        return;
    }
    uint8_t buf[LOG_SLOT_SIZE];
    LogPayload h;
    h.t_ms = (uint32_t)millis();
    h.level = (uint8_t)level;  // LOG_LEVEL_* == jrs::LogLevel numbering
    memcpy(buf, &h, sizeof(h));
    int n = snprintf((char*)buf + sizeof(h), LOG_SLOT_SIZE - sizeof(h), "[%s] %s", tag, message);
    if (n < 0) {
        return;
    }
    size_t len = sizeof(h) + ((size_t)n < LOG_SLOT_SIZE - sizeof(h) ? (size_t)n : LOG_SLOT_SIZE - sizeof(h) - 1);
    s_logLock.lock();
    s_logQ.push(buf, len);
    s_logLock.unlock();
}

static void setLogForwarding(bool enable) {
    s_logForwarding = enable;
    if (!enable) {
        s_logQ.clear();
    }
}

static bool popLogLine(LogPayload& hdr, char* text, size_t cap, size_t* len) {
    uint8_t buf[LOG_SLOT_SIZE];
    size_t n = s_logQ.pop(buf, sizeof(buf));
    if (n < sizeof(LogPayload)) {
        return false;
    }
    memcpy(&hdr, buf, sizeof(hdr));
    size_t t = n - sizeof(LogPayload);
    if (t > cap) {
        t = cap;
    }
    memcpy(text, buf + sizeof(LogPayload), t);
    *len = t;
    return true;
}

// ---------------------------------------------------------------------------
// Device RobotApi (one per transport, so OTA ownership is per transport)
// ---------------------------------------------------------------------------

namespace {

class DeviceRobot : public RobotApi {
public:
    explicit DeviceRobot(uint8_t transport) : _transport(transport) {}

    uint32_t nowMs() override { return (uint32_t)millis(); }
    ParamRegistry& params() override { return g_params; }
    EventRing& events() override { return g_events; }
    TelemetryRing& telemetry() override { return g_telemetry; }
    ControlArbiter& arbiter() override { return g_arbiter; }

    void fillInfo(InfoPayload& info) override { linkFillInfo(info); }
    void fillStatus(StatusPayload& st) override { linkFillStatus(st); }
    bool otaActive() override { return g_otaActive; }
    bool motionIdle() override { return robotMotionIdle(); }
    bool rebootPending() override { return otaRebootPending(); }

    void setVirtualGamepad(const GamepadPayload& g) override { robotSetVirtualGamepad(g); }
    void setArmTarget(float left, float right) override { robotSetArmTarget(left, right); }
    void setDrive(float left, float right) override { robotSetDrive(left, right); }
    uint8_t action(uint8_t a, float arg0, float arg1) override { return robotAction(a, arg0, arg1); }

    uint8_t paramStore(uint8_t op) override {
        // No flash writes while anything moves (AGENTS.md safety rule).
        if (op == PSTORE_SAVE && robotMotorsActive()) {
            return ST_NOT_ALLOWED;
        }
        return paramsStore(op);
    }

    void requestReboot(uint32_t delayMs) override { otaScheduleReboot(delayMs); }

    // Link sessions run on the control loop: these never block on the OTA lock.
    uint8_t otaBegin(uint32_t size, const uint8_t sha256[32]) override {
        return otaLinkBegin(_transport, size, sha256);
    }
    uint8_t otaData(uint32_t offset, const uint8_t* data, size_t len, uint32_t* received) override {
        return otaLinkData(_transport, offset, data, len, received);
    }
    uint8_t otaEnd() override { return otaLinkEnd(_transport); }
    void otaAbort() override { otaLinkAbort(_transport, ST_FAILED); }

    void setLogForwarding(bool enable) override {
        if (_transport == SRC_BLE) {
            ::setLogForwarding(enable);
        }
    }
    bool popLog(LogPayload& hdr, char* text, size_t cap, size_t* len) override {
        return _transport == SRC_BLE && popLogLine(hdr, text, cap, len);
    }

private:
    uint8_t _transport;
};

class BleOutput : public LinkOutput {
public:
    size_t maxMessage() const override {
        if (!bleLinkReady()) {
            return 0;
        }
        uint16_t mtu = bleLinkMtu();
        size_t m = mtu > 3 ? (size_t)(mtu - 3) : 0;
        return m > MAX_MESSAGE ? MAX_MESSAGE : m;
    }
    size_t freeSlots() const override { return bleLinkTxFree(); }
    bool send(const uint8_t* msg, size_t len) override { return bleLinkSend(msg, len); }
    uint16_t linkMtu() const override { return bleLinkMtu(); }
};

// Collects replies as [u16 len][message]... for the HTTP response.
class HttpOutput : public LinkOutput {
public:
    void reset(uint8_t* buf, size_t cap) {
        _buf = buf;
        _cap = cap;
        _len = 0;
    }
    size_t length() const { return _len; }
    size_t maxMessage() const override { return MAX_MESSAGE; }
    size_t freeSlots() const override { return _buf ? (_cap - _len) / (MAX_MESSAGE + 2) : 0; }
    bool send(const uint8_t* msg, size_t len) override {
        if (_buf == nullptr || _len + 2 + len > _cap) {
            return false;
        }
        _buf[_len] = (uint8_t)(len & 0xFF);
        _buf[_len + 1] = (uint8_t)(len >> 8);
        memcpy(_buf + _len + 2, msg, len);
        _len += 2 + len;
        return true;
    }
    uint16_t linkMtu() const override { return 0; }

private:
    uint8_t* _buf = nullptr;
    size_t _cap = 0;
    size_t _len = 0;
};

DeviceRobot s_bleRobot(SRC_BLE);
DeviceRobot s_httpRobot(SRC_WIFI);
BleOutput s_bleOut;
HttpOutput s_httpOut;
LinkSession s_bleSession(s_bleRobot, s_bleOut, SRC_BLE, true);
LinkSession s_httpSession(s_httpRobot, s_httpOut, SRC_WIFI, false);

uint32_t s_lastConnectCount = 0;
uint32_t s_lastDisconnectCount = 0;
uint8_t s_rxBuf[MAX_MESSAGE + 8];  // ATT writes up to MTU-3 = 514 bytes

// HTTP mailbox
const size_t HTTP_REQ_CAP = 4096;
const size_t HTTP_RESP_CAP = 24 * 1024;
enum HttpState : uint8_t { HTTP_IDLE = 0, HTTP_PENDING, HTTP_BUSY, HTTP_DONE };
SemaphoreHandle_t s_httpMutex = nullptr;
SemaphoreHandle_t s_httpDone = nullptr;
uint8_t* s_httpReq = nullptr;
uint8_t* s_httpResp = nullptr;
volatile size_t s_httpReqLen = 0;
volatile size_t s_httpRespLen = 0;
volatile uint8_t s_httpState = HTTP_IDLE;
portMUX_TYPE s_httpMux = portMUX_INITIALIZER_UNLOCKED;

}  // namespace

// ---------------------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------------------

void linkServiceBegin() {
    size_t got = 0;
    void* lq = psramAlloc(MsgQueue::storageBytes(LOG_SLOTS, LOG_SLOT_SIZE), 0, &got, "log queue");
    if (lq) {
        s_logQ.init((uint8_t*)lq, LOG_SLOTS, LOG_SLOT_SIZE);
    }
    s_httpReq = (uint8_t*)psramAlloc(HTTP_REQ_CAP, 0, nullptr, "/api/link request");
    s_httpResp = (uint8_t*)psramAlloc(HTTP_RESP_CAP, 0, nullptr, "/api/link response");
    s_httpMutex = xSemaphoreCreateMutex();
    s_httpDone = xSemaphoreCreateBinary();

    s_bleSession.reset();
    s_httpSession.reset();
    s_lastConnectCount = bleLinkConnectCount();
    s_lastDisconnectCount = bleLinkDisconnectCount();
    debugLogSetHook(&logHook);
}

static void onBleDisconnect() {
    uint32_t now = (uint32_t)millis();
    LOG_INFO(TAG, "Link client disconnected");
    recordEvent(telemetry::EV_LINK_DISCONNECT);
    g_arbiter.sourceLost(SRC_BLE, now);  // lease loss = gamepad disconnect
    otaAbortTransport(SRC_BLE);
    s_bleSession.reset();
    // (stale RX messages are dropped by bleLinkReceive's generation check)
}

static void onBleConnect() {
    LOG_INFO(TAG, "Link client connected (MTU %u)", bleLinkMtu());
    recordEvent(telemetry::EV_LINK_CONNECT, (float)bleLinkMtu());
    s_bleSession.reset();
}

static void linkHttpService();

void linkServicePoll() {
    uint32_t dc = bleLinkDisconnectCount();
    if (dc != s_lastDisconnectCount) {
        s_lastDisconnectCount = dc;
        onBleDisconnect();
    }
    uint32_t cc = bleLinkConnectCount();
    if (cc != s_lastConnectCount) {
        s_lastConnectCount = cc;
        if (bleLinkConnected()) {
            onBleConnect();
        }
    }
    g_linkClientConnected = bleLinkConnected();

    for (int i = 0; i < 16; i++) {
        size_t n = bleLinkReceive(s_rxBuf, sizeof(s_rxBuf));
        if (n == 0) {
            break;
        }
        s_bleSession.handle(s_rxBuf, n);
    }

    linkHttpService();
}

void linkServicePump() {
    if (bleLinkReady()) {
        s_bleSession.pump();
    }
    bleLinkKick();
}

uint32_t linkTelemDropped() {
    return s_bleSession.telemDropped();
}

bool linkStreaming() {
    return s_bleSession.streamEnabled();
}

// ---------------------------------------------------------------------------
// WiFi /api/link mailbox
// ---------------------------------------------------------------------------

uint8_t* linkHttpAcquire(size_t* cap) {
    if (s_httpReq == nullptr || s_httpResp == nullptr || s_httpMutex == nullptr) {
        return nullptr;
    }
    if (xSemaphoreTake(s_httpMutex, pdMS_TO_TICKS(3000)) != pdTRUE) {
        return nullptr;
    }
    *cap = HTTP_REQ_CAP;
    return s_httpReq;
}

bool linkHttpRun(size_t reqLen, const uint8_t** resp, size_t* respLen) {
    s_httpReqLen = reqLen;
    xSemaphoreTake(s_httpDone, 0);  // clear a stale completion
    portENTER_CRITICAL(&s_httpMux);
    s_httpState = HTTP_PENDING;
    portEXIT_CRITICAL(&s_httpMux);

    if (xSemaphoreTake(s_httpDone, pdMS_TO_TICKS(2000)) != pdTRUE) {
        bool cancelled = false;
        portENTER_CRITICAL(&s_httpMux);
        if (s_httpState == HTTP_PENDING) {
            s_httpState = HTTP_IDLE;  // the loop never picked it up
            cancelled = true;
        }
        portEXIT_CRITICAL(&s_httpMux);
        if (cancelled) {
            return false;
        }
        xSemaphoreTake(s_httpDone, portMAX_DELAY);  // being processed right now
    }
    *resp = s_httpResp;
    *respLen = s_httpRespLen;
    return true;
}

void linkHttpRelease() {
    portENTER_CRITICAL(&s_httpMux);
    s_httpState = HTTP_IDLE;
    portEXIT_CRITICAL(&s_httpMux);
    xSemaphoreGive(s_httpMutex);
}

static void linkHttpService() {
    portENTER_CRITICAL(&s_httpMux);
    bool pending = (s_httpState == HTTP_PENDING);
    if (pending) {
        s_httpState = HTTP_BUSY;
    }
    portEXIT_CRITICAL(&s_httpMux);
    if (!pending) {
        return;
    }

    s_httpOut.reset(s_httpResp, HTTP_RESP_CAP);
    size_t len = s_httpReqLen;
    size_t pos = 0;
    while (pos + 2 <= len) {
        size_t n = (size_t)s_httpReq[pos] | ((size_t)s_httpReq[pos + 1] << 8);
        pos += 2;
        if (n == 0 || pos + n > len) {
            break;
        }
        s_httpSession.handle(s_httpReq + pos, n);
        pos += n;
    }
    // Multi-message replies (PARAM_LIST, EVENTS_GET) go into the same response.
    for (int i = 0; i < 64 && s_httpSession.jobsPending(); i++) {
        size_t before = s_httpOut.length();
        s_httpSession.pumpJobs();
        if (s_httpOut.length() == before) {
            break;
        }
    }
    s_httpSession.cancelJobs();
    s_httpRespLen = s_httpOut.length();

    portENTER_CRITICAL(&s_httpMux);
    s_httpState = HTTP_DONE;
    portEXIT_CRITICAL(&s_httpMux);
    xSemaphoreGive(s_httpDone);
}
