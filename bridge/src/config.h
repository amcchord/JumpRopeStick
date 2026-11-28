// =============================================================================
// JRS bridge (M5Stack Core2) - build-time configuration
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifndef JRS_BRIDGE_VERSION
#define JRS_BRIDGE_VERSION "0.1.0"
#endif

namespace cfg {

// ---- USB serial (host link) -------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 921600;
constexpr size_t SERIAL_RX_BUFFER = 8192;   // ~90 ms of input at line rate
constexpr size_t SERIAL_TX_BUFFER = 16384;  // ~180 ms of output at line rate

// ---- BLE central ------------------------------------------------------------
// Connection interval in 1.25 ms units: 9 = 11.25 ms, 12 = 15 ms.
constexpr uint16_t CONN_INTERVAL_MIN = 9;
constexpr uint16_t CONN_INTERVAL_MAX = 12;
constexpr uint16_t CONN_LATENCY = 0;
constexpr uint16_t SUPERVISION_TIMEOUT = 200;  // 10 ms units -> 2 s
constexpr uint32_t CONNECT_TIMEOUT_MS = 4000;
constexpr uint16_t DATA_LEN_OCTETS = 251;      // LE data length extension
constexpr uint32_t AUTO_SCAN_WINDOW_MS = 5000;  // auto-connect scan, restarted while searching
constexpr uint32_t HOST_SCAN_MS = 3000;          // BRIDGE_SCAN duration
constexpr uint16_t SCAN_INTERVAL_MS = 60;
constexpr uint16_t SCAN_WINDOW_MS = 50;
constexpr uint32_t BACKOFF_INITIAL_MS = 250;
constexpr uint32_t BACKOFF_MAX_MS = 5000;
constexpr uint32_t STABLE_LINK_MS = 10000;  // a link that lasted this long resets the backoff
constexpr uint32_t RSSI_POLL_MS = 1000;
// Write-without-response back-pressure: retry this many times, 1 ms apart, then drop.
constexpr int WRITE_RETRIES = 4;

// ---- Tasks ------------------------------------------------------------------
constexpr uint32_t LINK_TASK_STACK = 8192;
constexpr uint32_t LINK_TASK_PRIO = 5;  // above loop() (1), below the NimBLE host task
constexpr uint32_t BLE_TASK_STACK = 6144;
constexpr uint32_t BLE_TASK_PRIO = 4;
constexpr int APP_CORE = 1;  // NimBLE host + controller run on core 0

// ---- Timing -----------------------------------------------------------------
constexpr uint32_t STATUS_PERIOD_MS = 1000;   // unsolicited BRIDGE_STATUS
constexpr uint32_t SNAPSHOT_PERIOD_MS = 100;  // link task -> UI snapshot
constexpr uint32_t DROP_LOG_PERIOD_MS = 1000; // rate-limited BRIDGE_LOG for drops
constexpr uint32_t HOST_ACTIVE_MS = 1500;     // "host active" indicator window

// ---- Screen -----------------------------------------------------------------
constexpr uint32_t UI_MIN_FRAME_MS = 100;  // <= 10 Hz
constexpr uint32_t UI_IDLE_FRAME_MS = 250; // redraw at least 4 Hz (uptime, rates)
constexpr uint32_t HOLD_MS = 1000;         // B = clear e-stop, C = reconnect
constexpr uint8_t BRIGHTNESS = 160;

}  // namespace cfg
