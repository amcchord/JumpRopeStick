#pragma once

// =============================================================================
// OTA Manager - firmware updates over WiFi (POST /api/ota) and the link
// =============================================================================
// Wraps the portable OtaSession (main/core/robot_ota.h) with the ESP-IDF
// backends: esp_ota_* with OTA_WITH_SEQUENTIAL_WRITES into the next OTA slot
// and SHA-256 via mbedtls. One session at a time, shared by all transports
// and serialised by a mutex. Only allowed while the robot is idle; while a
// session is open g_otaActive is set and robot_control stops the arm motors
// and blocks all input (mode "ota").
//
// Rollback: the bootloader has CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE. A new
// image starts in PENDING_VERIFY and is marked valid by otaService() after
// OTA_HEALTHY_MS of main loop; a reset before that rolls back.
// =============================================================================

#include <Arduino.h>

static const uint32_t OTA_HEALTHY_MS = 15000;

// Log the running partition / OTA state and create the session lock.
void otaManagerBegin();

// `transport` is the jrs::robot::LinkSource that owns the session
// (SRC_BLE, SRC_WIFI); `source` is the OtaSource recorded in EV_OTA_BEGIN.
// All return jrs::Status codes (see OtaSession).
uint8_t otaBegin(uint32_t size, const uint8_t sha256[32], uint8_t source, uint8_t transport);
uint8_t otaData(uint8_t transport, uint32_t offset, const uint8_t* data, size_t len, uint32_t* received);
uint8_t otaEnd(uint8_t transport);  // ST_OK -> reboot scheduled in 500 ms
void otaAbort(uint8_t transport, uint8_t status);  // only the owner's session
void otaAbortTransport(uint8_t transport);           // e.g. BLE disconnect

// CPU1 loop: inactivity timeout, scheduled reboot, mark-valid after a healthy run.
void otaService();

// Reboot `delayMs` from now (from the CPU1 loop; arm motors are stopped first).
void otaScheduleReboot(uint32_t delayMs);

// INFO ota_state: 0 = normal, 1 = pending verify, 2 = update in progress.
uint8_t otaInfoState();

// Running partition label ("ota_0", ...).
const char* otaRunningPartition();
