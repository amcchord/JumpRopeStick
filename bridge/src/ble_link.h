// =============================================================================
// BLE central for the JRS robot (NimBLE-Arduino 2.x)
// =============================================================================
// Owns one NimBLE client and a "ble" task that scans, connects, discovers
// the JRS service, subscribes to TX notifications and reconnects with backoff.
//
// Threading:
//   * NimBLE host task (core 0): scan/notify/disconnect callbacks. They only
//     copy data into lock-free/queue structures and set atomics.
//   * ble task (core 1): all blocking NimBLE calls (connect, discovery,
//     subscribe, scan control, RSSI) and BRIDGE_CONNECT/DISCONNECT/SCAN commands.
//   * link task (core 1): write() (raw ble_gattc_write_no_rsp_flat with cached
//     handles, safe across tasks), notifications() consumer, popEvent(),
//     request*() producers.
//   * UI (loop task): linkInfo()/stats() reads only.
// =============================================================================
#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stddef.h>
#include <stdint.h>

#include "core/bridge_types.h"
#include "core/bridge_spsc_ring.h"

namespace blelink {

// 64 notifications of up to MAX_MESSAGE bytes (~33 KB): ~0.6 s of 100 Hz TELEM.
using NotifyRing = jrs::bridge::SpscMessageRing<64, jrs::MAX_MESSAGE>;

enum class EventType : uint8_t {
    ScanResult,  // addr/rssi/name for BRIDGE_SCAN `seq`
    ScanDone,    // status/count for BRIDGE_SCAN `seq`
    LinkUp,
    LinkDown,
};

struct Event {
    EventType type;
    uint8_t status;
    int8_t rssi;
    uint16_t seq;
    uint16_t count;
    uint8_t addr[6];
    char name[32];
};

struct Stats {
    uint32_t connects;
    uint32_t disconnects;
    uint32_t connectFailures;
    uint32_t writeRetries;
    uint32_t writeBusy;
    int lastWriteError;
    int lastDisconnectReason;
    uint32_t notifyOverflows;  // ring full
    uint32_t notifyRejected;   // notification > MAX_MESSAGE
    uint32_t ringHighWater;
    uint16_t connInterval;     // 1.25 ms units, 0 if not connected
    bool autoConnect;
    bool hostScanActive;
    char target[jrs::bridge::MAX_TARGET_LEN + 1];
};

// Initialise NimBLE and start the ble task. `savedTarget` = BRIDGE_CONNECT filter from NVS.
void begin(const char* savedTarget);
// Task to wake (xTaskNotifyGive) whenever a notification is queued.
void setConsumerTask(TaskHandle_t task);

void linkInfo(jrs::bridge::LinkInfo& out);
void stats(Stats& out);

// Write one message to the robot's RX characteristic (write without response).
// Retries up to cfg::WRITE_RETRIES x 1 ms on stack back-pressure.
jrs::bridge::SendResult write(const uint8_t* msg, size_t len);

NotifyRing& notifications();
bool popEvent(Event& ev);

// Commands (non-blocking; executed by the ble task). Return a jrs::Status.
uint8_t requestConnect(const char* filter);  // save filter, (re)connect, enable auto-connect
uint8_t requestDisconnect();                 // disconnect and stop auto-connect
uint8_t requestScan(uint16_t seq);           // ST_BUSY while connecting / another scan runs
void requestReconnect();                     // button C hold: drop link, re-enable auto-connect, rescan

}  // namespace blelink
