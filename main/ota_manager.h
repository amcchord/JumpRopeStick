#pragma once

// =============================================================================
// OTA Manager - firmware updates over WiFi (POST /api/ota) and the link
// =============================================================================
// Wraps the portable OtaSession (main/core/robot_ota.h) with the ESP-IDF
// backends: esp_ota_* with OTA_WITH_SEQUENTIAL_WRITES into the next OTA slot
// and SHA-256 via mbedtls. One session at a time, shared by all transports.
//
// Opening a session always goes through the CPU1 control loop first
// ("prepare"): it re-checks motion idle with its own state (no state machine,
// wheels neutral, arms not moving), refuses while a post-OTA reboot is
// pending, stops the arm motors (arms merely holding a pose go slack), forces
// the wheels to neutral and enters OTA mode (g_otaActive: all input blocked).
// Only then may esp_ota_begin / flash writes start. The link already runs on
// the loop; POST /api/ota hands its begin to the loop and waits up to ~1 s.
// OTA is allowed while e-stopped (motors are stopped then).
//
// The control loop never blocks on the session mutex: loop-side calls
// try-lock and answer ST_BUSY (or defer an abort) when the httpd task holds it.
//
// Rollback: CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE. A new image starts in
// PENDING_VERIFY; otaService() confirms it once it has run OTA_HEALTHY_MS and
// the robot is idle with the wheels neutral (confirming writes flash), and
// keeps retrying until that succeeds. A reset before that rolls back.
// =============================================================================

#include <Arduino.h>

static const uint32_t OTA_HEALTHY_MS = 15000;

// Log the running partition / OTA state and create the session lock.
void otaManagerBegin();

// ---- Link (CPU1 control loop) ---------------------------------------------
// `transport` = jrs::robot::LinkSource owning the session (SRC_BLE, SRC_WIFI
// for /api/link). All return jrs::Status codes (see OtaSession).
uint8_t otaLinkBegin(uint8_t transport, uint32_t size, const uint8_t sha256[32]);
uint8_t otaLinkData(uint8_t transport, uint32_t offset, const uint8_t* data, size_t len, uint32_t* received);
uint8_t otaLinkEnd(uint8_t transport);  // ST_OK -> reboot scheduled in 500 ms
void otaLinkAbort(uint8_t transport, uint8_t status);
void otaAbortTransport(uint8_t transport);  // link loss; deferred if the lock is busy

// ---- POST /api/ota (httpd task) --------------------------------------------
uint8_t otaHttpBegin(uint32_t size, const uint8_t sha256[32]);  // waits for the loop's prepare
uint8_t otaHttpData(uint32_t offset, const uint8_t* data, size_t len, uint32_t* received);
uint8_t otaHttpEnd();
void otaHttpAbort(uint8_t status);

// CPU1 loop: WiFi begin hand-off, deferred aborts, inactivity timeout,
// scheduled reboot, confirming new firmware.
void otaService();

// Reboot `delayMs` from now (performed by otaService on the loop; arm motors
// are stopped first). Callers check motion idle first.
void otaScheduleReboot(uint32_t delayMs);
bool otaRebootPending();

// INFO ota_state: 0 = normal, 1 = pending verify, 2 = update in progress.
uint8_t otaInfoState();

// Running partition label ("ota_0", ...).
const char* otaRunningPartition();
