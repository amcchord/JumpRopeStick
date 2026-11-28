// =============================================================================
// Link task: the bridge's data path
// =============================================================================
// One FreeRTOS task (core 1, priority above loop()) owns the Router, the
// e-stop controller and the USB serial port:
//   serial RX -> Router -> blelink::write()            (host -> robot)
//   blelink notification ring -> Router -> serial TX   (robot -> host)
//   blelink events (scan results, link up/down), diag log lines,
//   UI commands (E-STOP / CLEAR / RECONNECT), 1 Hz BRIDGE_STATUS.
// It wakes on every BLE notification (task notify) and at least every 1 ms.
// The UI never touches the router: it reads a Snapshot published every 100 ms.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "ble_link.h"
#include "core/bridge_router.h"
#include "diag_log.h"

namespace linksvc {

enum class UiCommand : uint8_t {
    Estop,       // button A
    ClearEstop,  // button B held
    Reconnect,   // button C held
};

constexpr size_t LOG_LINES = 6;

struct Snapshot {
    uint32_t nowMs;
    jrs::bridge::LinkInfo link;
    blelink::Stats ble;
    jrs::bridge::RouterCounters counters;
    uint32_t crcErrors;
    uint32_t hostBytes;

    // Robot (from the telemetry peek; "fresh" = seen within PEEK_FRESH_MS)
    bool modeKnown;
    uint8_t mode;
    bool telemFresh;
    float pitchDeg;
    float vbusV;
    uint16_t flags;
    bool estopReported;
    bool leaseHeld;
    bool statusFresh;
    uint8_t gamepads;
    uint8_t motors;
    uint16_t loopHz;
    uint32_t telemDropped;
    bool infoValid;
    bool schemaMismatch;
    char robotFw[33];

    // E-stop controller
    uint8_t estopState;    // EstopController::State
    uint8_t estopOutcome;  // EstopController::Outcome
    uint32_t estopOutcomeMs;
    uint8_t estopRejectStatus;
    uint32_t estopSent;

    // Host
    bool hostSeen;
    uint32_t lastHostMs;

    // Recent BRIDGE_LOG lines, oldest first
    uint8_t logCount;
    uint8_t logLevel[LOG_LINES];
    char logText[LOG_LINES][diag::LINE_LEN];
    uint32_t logDropped;
};

void begin();
void post(UiCommand c);
// Copy the latest snapshot. Returns false before the first one is published.
bool snapshot(Snapshot& out);

}  // namespace linksvc
