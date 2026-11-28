#include "ble_link.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <freertos/queue.h>
#include <string.h>

#include <atomic>
#include <string>

#include "config.h"
#include "core/bridge_link_util.h"
#include "diag_log.h"
#include "settings.h"

using jrs::bridge::LinkInfo;
using jrs::bridge::SendResult;

namespace blelink {

namespace {

constexpr const char* TAG = "BLE";
constexpr size_t MAX_HOST_SCAN_RESULTS = 16;

enum class Phase : uint8_t { Idle, Backoff, Scanning, Connecting, Connected };

enum class Cmd : uint8_t { Connect, Disconnect, Scan, Reconnect };

struct Command {
    Cmd cmd;
    uint16_t seq;
    char filter[jrs::bridge::MAX_TARGET_LEN + 1];
};

struct ScanItem {
    uint8_t addr[6];
    uint8_t addrType;
    int8_t rssi;
    bool service;
    char name[32];
};

// ---- shared state (see threading notes in ble_link.h) ----------------------
NotifyRing s_ring;
std::atomic<TaskHandle_t> s_consumer{nullptr};

std::atomic<Phase> s_phase{Phase::Idle};
std::atomic<bool> s_linkUp{false};
std::atomic<uint16_t> s_connHandle{BLE_HS_CONN_HANDLE_NONE};
std::atomic<uint16_t> s_rxHandle{0};
std::atomic<uint16_t> s_mtu{0};
std::atomic<int8_t> s_rssi{0};
std::atomic<uint16_t> s_connItvl{0};
std::atomic<bool> s_disconnected{false};
std::atomic<int> s_disconnectReason{0};
std::atomic<bool> s_autoConnect{true};
std::atomic<bool> s_hostScanActive{false};
std::atomic<bool> s_scanEnded{false};

std::atomic<uint32_t> s_connects{0}, s_disconnects{0}, s_connectFailures{0};
std::atomic<uint32_t> s_writeRetries{0}, s_writeBusy{0};
std::atomic<int> s_lastWriteError{0};

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;  // guards s_peer* and s_targetCopy
uint8_t s_peerAddr[6] = {};
char s_peerName[jrs::bridge::ROBOT_NAME_LEN + 1] = {};
char s_targetCopy[jrs::bridge::MAX_TARGET_LEN + 1] = {};

QueueHandle_t s_cmdQueue = nullptr;
QueueHandle_t s_eventQueue = nullptr;
QueueHandle_t s_scanQueue = nullptr;

// ---- owned by the ble task -------------------------------------------------
NimBLEClient* s_client = nullptr;
NimBLEScan* s_scan = nullptr;
char s_target[jrs::bridge::MAX_TARGET_LEN + 1] = {};
jrs::bridge::Backoff s_backoff(cfg::BACKOFF_INITIAL_MS, cfg::BACKOFF_MAX_MS);
uint32_t s_retryAtMs = 0;
uint32_t s_connectedAtMs = 0;
uint32_t s_lastRssiMs = 0;

const NimBLEUUID& serviceUuid() {
    static const NimBLEUUID u(JRS_BLE_SERVICE_UUID);
    return u;
}
const NimBLEUUID& rxUuid() {
    static const NimBLEUUID u(JRS_BLE_RX_CHAR_UUID);
    return u;
}
const NimBLEUUID& txUuid() {
    static const NimBLEUUID u(JRS_BLE_TX_CHAR_UUID);
    return u;
}

void setPeer(const uint8_t* addr, const char* name) {
    taskENTER_CRITICAL(&s_mux);
    if (addr) {
        memcpy(s_peerAddr, addr, 6);
    } else {
        memset(s_peerAddr, 0, 6);
    }
    memset(s_peerName, 0, sizeof(s_peerName));
    if (name) {
        strncpy(s_peerName, name, sizeof(s_peerName) - 1);
    }
    taskEXIT_CRITICAL(&s_mux);
}

void setTarget(const char* t) {
    strncpy(s_target, t ? t : "", sizeof(s_target) - 1);
    s_target[sizeof(s_target) - 1] = '\0';
    taskENTER_CRITICAL(&s_mux);
    memcpy(s_targetCopy, s_target, sizeof(s_targetCopy));
    taskEXIT_CRITICAL(&s_mux);
}

void postEvent(const Event& ev) {
    if (s_eventQueue) {
        xQueueSend(s_eventQueue, &ev, pdMS_TO_TICKS(50));
    }
}

void postSimple(EventType t) {
    Event ev;
    memset(&ev, 0, sizeof(ev));
    ev.type = t;
    postEvent(ev);
}

// Robots are named "JRS-" + last two address bytes; use that until the scan
// response with the real name has been seen.
void displayName(const ScanItem& it, char* out, size_t outSize) {
    if (it.name[0]) {
        strncpy(out, it.name, outSize - 1);
        out[outSize - 1] = '\0';
    } else {
        snprintf(out, outSize, "JRS-%02X%02X?", it.addr[1], it.addr[0]);
    }
}

// ---- NimBLE callbacks (host task) ------------------------------------------
void onNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
    s_ring.push(data, len);  // a full ring is counted by the ring itself
    TaskHandle_t t = s_consumer.load(std::memory_order_relaxed);
    if (t) {
        xTaskNotifyGive(t);
    }
}

class ClientCallbacks : public NimBLEClientCallbacks {
public:
    void onDisconnect(NimBLEClient*, int reason) override {
        s_linkUp.store(false, std::memory_order_release);
        s_disconnectReason.store(reason);
        s_disconnected.store(true, std::memory_order_release);
    }
    void onConnectFail(NimBLEClient*, int reason) override { s_disconnectReason.store(reason); }
    void onMTUChange(NimBLEClient*, uint16_t mtu) override { s_mtu.store(mtu); }
    bool onConnParamsUpdateRequest(NimBLEClient*, const ble_gap_upd_params*) override {
        return true;  // the robot shares its radio with Bluepad32; let it choose
    }
};

class ScanCallbacks : public NimBLEScanCallbacks {
public:
    void onResult(const NimBLEAdvertisedDevice* dev) override {
        const bool svc = dev->isAdvertisingService(serviceUuid());
        std::string name;
        if (svc || dev->haveName()) {
            name = dev->getName();
        }
        if (!jrs::bridge::isJrsDevice(svc, name.c_str())) {
            return;
        }
        ScanItem it;
        memset(&it, 0, sizeof(it));
        const NimBLEAddress& a = dev->getAddress();
        memcpy(it.addr, a.getVal(), 6);
        it.addrType = a.getType();
        it.rssi = (int8_t)dev->getRSSI();
        it.service = svc;
        strncpy(it.name, name.c_str(), sizeof(it.name) - 1);
        xQueueSend(s_scanQueue, &it, 0);
    }
    void onScanEnd(const NimBLEScanResults&, int) override { s_scanEnded.store(true); }
};

ClientCallbacks s_clientCallbacks;
ScanCallbacks s_scanCallbacks;

// ---- ble task helpers --------------------------------------------------------
void clearLink() {
    s_linkUp.store(false, std::memory_order_release);
    s_connHandle.store(BLE_HS_CONN_HANDLE_NONE);
    s_rxHandle.store(0);
    s_mtu.store(0);
    s_rssi.store(0);
    s_connItvl.store(0);
}

void enterBackoff(bool failure) {
    if (!s_autoConnect.load()) {
        s_phase.store(Phase::Idle);
        setPeer(nullptr, nullptr);
        return;
    }
    uint32_t delayMs = failure ? s_backoff.next() : cfg::BACKOFF_INITIAL_MS;
    s_retryAtMs = millis() + delayMs;
    s_phase.store(Phase::Backoff);
    setPeer(nullptr, nullptr);
}

void stopScan() {
    if (s_scan->isScanning()) {
        s_scan->stop();
    }
}

void startAutoScan() {
    ScanItem junk;
    while (xQueueReceive(s_scanQueue, &junk, 0) == pdTRUE) {
    }
    s_scanEnded.store(false);
    if (s_scan->start(cfg::AUTO_SCAN_WINDOW_MS, false, true)) {
        s_phase.store(Phase::Scanning);
    } else {
        DLOG_W(TAG, "scan start failed");
        enterBackoff(true);
    }
}

bool failConnect(const char* what) {
    s_connectFailures++;
    DLOG_W(TAG, "connect failed: %s (rc=%d)", what, s_client->getLastError());
    if (s_client->isConnected()) {
        s_client->disconnect();
    }
    clearLink();
    enterBackoff(true);
    return false;
}

bool connectTo(const ScanItem& it) {
    char name[jrs::bridge::ROBOT_NAME_LEN + 1];
    displayName(it, name, sizeof(name));
    stopScan();
    s_phase.store(Phase::Connecting);
    setPeer(it.addr, name);
    s_disconnected.store(false);
    char addrText[18];
    jrs::bridge::formatAddress(it.addr, addrText, sizeof(addrText));
    DLOG_I(TAG, "connecting to %s (%s, %d dBm)", name, addrText, it.rssi);

    // NimBLEAddress(uint8_t[6], type) expects MSB-first text order; ours is LSB-first
    // (ble_addr_t / getVal() order), so build it from a ble_addr_t.
    ble_addr_t raw;
    raw.type = it.addrType;
    memcpy(raw.val, it.addr, 6);
    const NimBLEAddress addr(raw);
    if (!s_client->connect(addr, true, false, true)) {
        return failConnect("no connection");
    }
    NimBLERemoteService* svc = s_client->getService(serviceUuid());
    if (!svc) {
        return failConnect("JRS service not found");
    }
    NimBLERemoteCharacteristic* rx = svc->getCharacteristic(rxUuid());
    NimBLERemoteCharacteristic* tx = svc->getCharacteristic(txUuid());
    if (!rx || !tx) {
        return failConnect("RX/TX characteristic missing");
    }
    if (!rx->canWriteNoResponse() || !tx->canNotify()) {
        return failConnect("RX needs write-without-response, TX needs notify");
    }
    s_client->setDataLen(cfg::DATA_LEN_OCTETS);  // best effort
    if (!tx->subscribe(true, onNotify, true)) {
        return failConnect("subscribe failed");
    }
    if (s_disconnected.load() || !s_client->isConnected()) {
        return failConnect("dropped during setup");
    }

    s_connHandle.store(s_client->getConnHandle());
    s_rxHandle.store(rx->getHandle());
    uint16_t mtu = s_client->getMTU();
    if (mtu > s_mtu.load()) {
        s_mtu.store(mtu);
    }
    s_connItvl.store(s_client->getConnInfo().getConnInterval());
    s_rssi.store((int8_t)s_client->getRssi());
    s_connectedAtMs = millis();
    s_lastRssiMs = s_connectedAtMs;
    s_phase.store(Phase::Connected);
    s_linkUp.store(true, std::memory_order_release);
    s_connects++;
    DLOG_I(TAG, "connected %s mtu %u interval %.2f ms", name, (unsigned)s_mtu.load(),
           s_connItvl.load() * 1.25f);
    if (s_mtu.load() < jrs::MIN_LINK_MTU) {
        DLOG_W(TAG, "MTU %u < %u: robot cannot stream telemetry", (unsigned)s_mtu.load(),
               (unsigned)jrs::MIN_LINK_MTU);
    }
    postSimple(EventType::LinkUp);
    return true;
}

void handleLinkLoss() {
    s_disconnected.store(false);
    clearLink();
    s_disconnects++;
    const uint32_t upMs = millis() - s_connectedAtMs;
    DLOG_W(TAG, "disconnected (reason 0x%03X) after %lu s", (unsigned)s_disconnectReason.load(),
           (unsigned long)(upMs / 1000));
    postSimple(EventType::LinkDown);
    if (upMs >= cfg::STABLE_LINK_MS) {
        s_backoff.reset();
    }
    enterBackoff(upMs < cfg::STABLE_LINK_MS);
}

void addHostResult(ScanItem* results, size_t& n, const ScanItem& it) {
    for (size_t i = 0; i < n; i++) {
        if (memcmp(results[i].addr, it.addr, 6) == 0) {
            results[i].rssi = it.rssi;
            results[i].service = results[i].service || it.service;
            if (it.name[0]) {
                memcpy(results[i].name, it.name, sizeof(it.name));
            }
            return;
        }
    }
    if (n < MAX_HOST_SCAN_RESULTS) {
        results[n++] = it;
    }
}

void runHostScan(uint16_t seq) {
    static ScanItem results[MAX_HOST_SCAN_RESULTS];
    size_t n = 0;
    const bool searching = s_phase.load() == Phase::Scanning || s_phase.load() == Phase::Backoff;

    // The connected robot no longer advertises: report it first.
    if (s_linkUp.load()) {
        ScanItem cur;
        memset(&cur, 0, sizeof(cur));
        taskENTER_CRITICAL(&s_mux);
        memcpy(cur.addr, s_peerAddr, 6);
        memcpy(cur.name, s_peerName, sizeof(s_peerName));
        taskEXIT_CRITICAL(&s_mux);
        cur.rssi = s_rssi.load();
        cur.service = true;
        results[n++] = cur;
    }

    stopScan();
    ScanItem it;
    while (xQueueReceive(s_scanQueue, &it, 0) == pdTRUE) {
    }
    s_scanEnded.store(false);
    uint8_t status = jrs::ST_OK;
    if (!s_scan->start(cfg::HOST_SCAN_MS, false, true)) {
        status = jrs::ST_FAILED;
    } else {
        DLOG_I(TAG, "host scan (%lu ms)", (unsigned long)cfg::HOST_SCAN_MS);
        const uint32_t until = millis() + cfg::HOST_SCAN_MS + 500;
        while (s_scan->isScanning() && (int32_t)(millis() - until) < 0) {
            while (xQueueReceive(s_scanQueue, &it, pdMS_TO_TICKS(20)) == pdTRUE) {
                addHostResult(results, n, it);
            }
        }
        stopScan();
        while (xQueueReceive(s_scanQueue, &it, 0) == pdTRUE) {
            addHostResult(results, n, it);
        }
    }

    for (size_t i = 0; i < n; i++) {
        Event ev;
        memset(&ev, 0, sizeof(ev));
        ev.type = EventType::ScanResult;
        ev.seq = seq;
        ev.rssi = results[i].rssi;
        memcpy(ev.addr, results[i].addr, 6);
        memcpy(ev.name, results[i].name, sizeof(ev.name));
        postEvent(ev);
    }
    Event done;
    memset(&done, 0, sizeof(done));
    done.type = EventType::ScanDone;
    done.seq = seq;
    done.status = status;
    done.count = (uint16_t)n;
    postEvent(done);
    s_hostScanActive.store(false);
    DLOG_I(TAG, "host scan done: %u robot(s)", (unsigned)n);

    // Resume searching; connect straight away if the scan already found our target.
    if (searching && s_autoConnect.load() && !s_linkUp.load()) {
        for (size_t i = 0; i < n; i++) {
            if (jrs::bridge::matchesTarget(s_target, results[i].service, results[i].name, results[i].addr)) {
                connectTo(results[i]);
                return;
            }
        }
        startAutoScan();
    }
}

void handleCommand(const Command& c) {
    switch (c.cmd) {
        case Cmd::Connect: {
            if (settings::saveTarget(c.filter)) {
                DLOG_I(TAG, "target saved: \"%s\"", c.filter);
            }
            setTarget(c.filter);
            s_autoConnect.store(true);
            s_backoff.reset();
            const Phase ph = s_phase.load();
            if (ph == Phase::Connected && s_linkUp.load()) {
                LinkInfo li;
                linkInfo(li);
                if (!jrs::bridge::matchesTarget(s_target, true, li.name, li.addr)) {
                    DLOG_I(TAG, "switching robot -> \"%s\"", s_target[0] ? s_target : "(any)");
                    s_client->disconnect();  // handleLinkLoss() then rescans
                }
            } else if (ph == Phase::Idle || ph == Phase::Backoff) {
                startAutoScan();
            }
            break;
        }
        case Cmd::Disconnect:
            s_autoConnect.store(false);
            stopScan();
            if (s_client->isConnected()) {
                DLOG_I(TAG, "disconnect requested");
                s_client->disconnect();  // handleLinkLoss() -> Idle
            } else {
                s_phase.store(Phase::Idle);
                setPeer(nullptr, nullptr);
            }
            break;
        case Cmd::Reconnect:
            DLOG_I(TAG, "reconnect requested");
            s_autoConnect.store(true);
            s_backoff.reset();
            if (s_client->isConnected()) {
                s_client->disconnect();
            } else if (s_phase.load() != Phase::Connecting) {
                startAutoScan();
            }
            break;
        case Cmd::Scan:
            runHostScan(c.seq);
            break;
    }
}

void bleTask(void*) {
    if (s_autoConnect.load()) {
        startAutoScan();
    }
    for (;;) {
        Command c;
        if (xQueueReceive(s_cmdQueue, &c, pdMS_TO_TICKS(20)) == pdTRUE) {
            handleCommand(c);
        }
        const uint32_t now = millis();

        if (s_disconnected.load(std::memory_order_acquire) && s_phase.load() == Phase::Connected) {
            handleLinkLoss();
            continue;
        }

        switch (s_phase.load()) {
            case Phase::Idle:
            case Phase::Connecting:
                break;
            case Phase::Backoff:
                if ((int32_t)(now - s_retryAtMs) >= 0) {
                    startAutoScan();
                }
                break;
            case Phase::Scanning: {
                ScanItem it;
                bool connected = false;
                while (!connected && xQueueReceive(s_scanQueue, &it, 0) == pdTRUE) {
                    if (jrs::bridge::matchesTarget(s_target, it.service, it.name, it.addr)) {
                        connected = connectTo(it);
                        if (!connected) {
                            break;  // backoff
                        }
                    }
                }
                if (!connected && s_phase.load() == Phase::Scanning && s_scanEnded.load() && !s_scan->isScanning()) {
                    startAutoScan();  // keep searching in windows
                }
                break;
            }
            case Phase::Connected:
                if (!s_client->isConnected()) {
                    handleLinkLoss();
                } else if (now - s_lastRssiMs >= cfg::RSSI_POLL_MS) {
                    s_lastRssiMs = now;
                    int rssi = s_client->getRssi();
                    if (rssi != 0) {
                        s_rssi.store((int8_t)rssi);
                    }
                    s_connItvl.store(s_client->getConnInfo().getConnInterval());
                }
                break;
        }
    }
}

bool sendCommand(const Command& c) { return s_cmdQueue && xQueueSend(s_cmdQueue, &c, 0) == pdTRUE; }

}  // namespace

// -----------------------------------------------------------------------------
// Public API
// -----------------------------------------------------------------------------
void begin(const char* savedTarget) {
    s_cmdQueue = xQueueCreate(8, sizeof(Command));
    s_eventQueue = xQueueCreate(24, sizeof(Event));
    s_scanQueue = xQueueCreate(24, sizeof(ScanItem));
    setTarget(savedTarget);

    NimBLEDevice::init("JRS-Bridge");
    NimBLEDevice::setMTU(jrs::bridge::PREFERRED_ATT_MTU);
    NimBLEDevice::setPower(9);  // dBm

    s_scan = NimBLEDevice::getScan();
    s_scan->setScanCallbacks(&s_scanCallbacks, true);  // duplicates on: catch the scan response name
    s_scan->setActiveScan(true);
    s_scan->setInterval(cfg::SCAN_INTERVAL_MS);
    s_scan->setWindow(cfg::SCAN_WINDOW_MS);
    s_scan->setMaxResults(0);  // results go to the callback only

    s_client = NimBLEDevice::createClient();
    s_client->setClientCallbacks(&s_clientCallbacks, false);
    s_client->setConnectionParams(cfg::CONN_INTERVAL_MIN, cfg::CONN_INTERVAL_MAX, cfg::CONN_LATENCY,
                                  cfg::SUPERVISION_TIMEOUT);
    s_client->setConnectTimeout(cfg::CONNECT_TIMEOUT_MS);
    s_client->setConnectRetries(1);

    xTaskCreatePinnedToCore(bleTask, "ble", cfg::BLE_TASK_STACK, nullptr, cfg::BLE_TASK_PRIO, nullptr, cfg::APP_CORE);
}

void setConsumerTask(TaskHandle_t task) { s_consumer.store(task); }

void linkInfo(LinkInfo& out) {
    out = LinkInfo();
    const bool up = s_linkUp.load(std::memory_order_acquire);
    const Phase ph = s_phase.load();
    if (up) {
        out.state = jrs::BL_CONNECTED;
        out.mtu = s_mtu.load();
        if (out.mtu < jrs::bridge::DEFAULT_ATT_MTU) {
            out.mtu = jrs::bridge::DEFAULT_ATT_MTU;
        }
        out.rssi = s_rssi.load();
    } else if (ph == Phase::Connecting) {
        out.state = jrs::BL_CONNECTING;
    } else if (ph == Phase::Idle) {
        out.state = jrs::BL_IDLE;
    } else {
        out.state = jrs::BL_SCANNING;
    }
    if (up || ph == Phase::Connecting) {
        taskENTER_CRITICAL(&s_mux);
        memcpy(out.addr, s_peerAddr, 6);
        memcpy(out.name, s_peerName, sizeof(out.name));
        taskEXIT_CRITICAL(&s_mux);
    }
}

void stats(Stats& out) {
    memset(&out, 0, sizeof(out));
    out.connects = s_connects.load();
    out.disconnects = s_disconnects.load();
    out.connectFailures = s_connectFailures.load();
    out.writeRetries = s_writeRetries.load();
    out.writeBusy = s_writeBusy.load();
    out.lastWriteError = s_lastWriteError.load();
    out.lastDisconnectReason = s_disconnectReason.load();
    out.notifyOverflows = s_ring.overflows();
    out.notifyRejected = s_ring.rejected();
    out.ringHighWater = s_ring.highWater();
    out.connInterval = s_linkUp.load() ? s_connItvl.load() : 0;
    out.autoConnect = s_autoConnect.load();
    out.hostScanActive = s_hostScanActive.load();
    taskENTER_CRITICAL(&s_mux);
    memcpy(out.target, s_targetCopy, sizeof(out.target));
    taskEXIT_CRITICAL(&s_mux);
}

SendResult write(const uint8_t* msg, size_t len) {
    if (!s_linkUp.load(std::memory_order_acquire)) {
        return SendResult::NotConnected;
    }
    if (len > jrs::bridge::maxMessageForMtu(s_mtu.load())) {
        return SendResult::TooLong;
    }
    const uint16_t conn = s_connHandle.load();
    const uint16_t handle = s_rxHandle.load();
    for (int attempt = 0;; attempt++) {
        const int rc = ble_gattc_write_no_rsp_flat(conn, handle, msg, (uint16_t)len);
        if (rc == 0) {
            return SendResult::Ok;
        }
        if (rc == BLE_HS_ENOTCONN || !s_linkUp.load()) {
            return SendResult::NotConnected;
        }
        if ((rc == BLE_HS_ENOMEM || rc == BLE_HS_EBUSY) && attempt < cfg::WRITE_RETRIES) {
            s_writeRetries++;
            vTaskDelay(1);
            continue;
        }
        s_writeBusy++;
        s_lastWriteError.store(rc);
        return SendResult::Busy;
    }
}

NotifyRing& notifications() { return s_ring; }

bool popEvent(Event& ev) { return s_eventQueue && xQueueReceive(s_eventQueue, &ev, 0) == pdTRUE; }

uint8_t requestConnect(const char* filter) {
    Command c;
    memset(&c, 0, sizeof(c));
    c.cmd = Cmd::Connect;
    strncpy(c.filter, filter ? filter : "", sizeof(c.filter) - 1);
    return sendCommand(c) ? jrs::ST_OK : jrs::ST_BUSY;
}

uint8_t requestDisconnect() {
    Command c;
    memset(&c, 0, sizeof(c));
    c.cmd = Cmd::Disconnect;
    return sendCommand(c) ? jrs::ST_OK : jrs::ST_BUSY;
}

uint8_t requestScan(uint16_t seq) {
    if (s_phase.load() == Phase::Connecting) {
        return jrs::ST_BUSY;
    }
    bool expected = false;
    if (!s_hostScanActive.compare_exchange_strong(expected, true)) {
        return jrs::ST_BUSY;  // one host scan at a time
    }
    Command c;
    memset(&c, 0, sizeof(c));
    c.cmd = Cmd::Scan;
    c.seq = seq;
    if (!sendCommand(c)) {
        s_hostScanActive.store(false);
        return jrs::ST_BUSY;
    }
    return jrs::ST_OK;
}

void requestReconnect() {
    Command c;
    memset(&c, 0, sizeof(c));
    c.cmd = Cmd::Reconnect;
    sendCommand(c);
}

}  // namespace blelink
