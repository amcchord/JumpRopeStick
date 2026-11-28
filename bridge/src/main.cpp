// =============================================================================
// JRS bridge - M5Stack Core2 firmware
// =============================================================================
// Bridges the host computer (USB serial, COBS+CRC frames, 921600 8N1) to the
// JumpRopeStick robot (BLE GATT, NimBLE central). See bridge/README.md and
// docs/protocol.md section 4.
//
// Tasks:
//   loopTask (core 1, prio 1)  screen + touch buttons          ui.cpp
//   link     (core 1, prio 5)  serial <-> router <-> BLE        link_service.cpp
//   ble      (core 1, prio 4)  scan / connect / reconnect       ble_link.cpp
//   NimBLE host (core 0)       callbacks -> ring / queues       ble_link.cpp
//
// USB serial carries only protocol frames. Diagnostics are BRIDGE_LOG frames.
// =============================================================================
#include <Arduino.h>
#include <M5Unified.h>
#include <esp_system.h>

#include "ble_link.h"
#include "config.h"
#include "core/bridge_types.h"
#include "diag_log.h"
#include "link_service.h"
#include "settings.h"
#include "ui.h"

void setup() {
    // 1. Nothing but frames may reach UART0: silence every logger first.
    diag::silenceConsole();
    diag::begin();

    // 2. Serial: buffers must be sized before begin().
    Serial.setRxBufferSize(cfg::SERIAL_RX_BUFFER);
    Serial.setTxBufferSize(cfg::SERIAL_TX_BUFFER);
    Serial.begin(cfg::SERIAL_BAUD);
    Serial.setDebugOutput(false);  // also detaches ets_printf from UART0

    // 3. Board (display, touch, PMIC). We own Serial, so M5Unified must not touch it.
    auto mcfg = M5.config();
    mcfg.serial_baudrate = 0;
    mcfg.internal_mic = false;
    mcfg.internal_spk = false;
    mcfg.internal_imu = false;
    M5.begin(mcfg);
    M5.Log.setLogLevel(m5::log_target_serial, ESP_LOG_NONE);
    M5.BtnB.setHoldThresh(cfg::HOLD_MS);
    M5.BtnC.setHoldThresh(cfg::HOLD_MS);
    diag::silenceConsole();  // in case a driver re-enabled esp_log

    // 4. BLE central, then the data path, then the screen.
    char target[jrs::bridge::MAX_TARGET_LEN + 1];
    settings::loadTarget(target, sizeof(target));
    blelink::begin(target);
    linksvc::begin();
    ui::begin();

    DLOG_I("Bridge", "JRS bridge %s up (reset reason %d), target \"%s\"", JRS_BRIDGE_VERSION, (int)esp_reset_reason(),
           target);
}

void loop() { ui::loop(); }
