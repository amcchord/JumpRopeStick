// =============================================================================
// OTA Manager - Implementation
// =============================================================================

#include "ota_manager.h"
#include "debug_log.h"
#include "arm_control.h"
#include "robot_control.h"

#include "jrs/protocol.h"
#include "robot_ota.h"

#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <mbedtls/sha256.h>

using namespace jrs;
using namespace jrs::robot;

static const char* TAG = "OTA";

// Defer Arduino's automatic "mark valid at boot" (esp32-hal-misc.c) so that
// otaService() only confirms an image after it has run healthily.
extern "C" bool verifyRollbackLater() {
    return true;
}

namespace {

class EspOtaFlash : public OtaFlash {
public:
    uint32_t maxImageSize() override {
        const esp_partition_t* p = esp_ota_get_next_update_partition(nullptr);
        return p ? (uint32_t)p->size : 0;
    }
    bool begin(uint32_t size) override {
        (void)size;
        _part = esp_ota_get_next_update_partition(nullptr);
        if (_part == nullptr) {
            LOG_ERROR(TAG, "No OTA partition (partition table without ota_0/ota_1?)");
            return false;
        }
        esp_err_t err = esp_ota_begin(_part, OTA_WITH_SEQUENTIAL_WRITES, &_handle);
        if (err != ESP_OK) {
            LOG_ERROR(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
            return false;
        }
        _open = true;
        LOG_INFO(TAG, "Writing to %s at 0x%lx (%lu bytes)", _part->label,
                 (unsigned long)_part->address, (unsigned long)size);
        return true;
    }
    bool write(const uint8_t* data, size_t len) override {
        esp_err_t err = esp_ota_write(_handle, data, len);
        if (err != ESP_OK) {
            LOG_ERROR(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
            return false;
        }
        return true;
    }
    bool finish() override {
        _open = false;
        esp_err_t err = esp_ota_end(_handle);
        if (err != ESP_OK) {
            LOG_ERROR(TAG, "esp_ota_end (image check) failed: %s", esp_err_to_name(err));
            return false;
        }
        err = esp_ota_set_boot_partition(_part);
        if (err != ESP_OK) {
            LOG_ERROR(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
            return false;
        }
        return true;
    }
    void abort() override {
        if (_open) {
            esp_ota_abort(_handle);
            _open = false;
        }
    }

private:
    const esp_partition_t* _part = nullptr;
    esp_ota_handle_t _handle = 0;
    bool _open = false;
};

class MbedSha256 : public OtaHasher {
public:
    void start() override {
        mbedtls_sha256_init(&_ctx);
        mbedtls_sha256_starts(&_ctx, 0);
    }
    void update(const uint8_t* data, size_t len) override { mbedtls_sha256_update(&_ctx, data, len); }
    void finish(uint8_t out[32]) override {
        mbedtls_sha256_finish(&_ctx, out);
        mbedtls_sha256_free(&_ctx);
    }

private:
    mbedtls_sha256_context _ctx;
};

EspOtaFlash s_flash;
MbedSha256 s_hasher;
OtaSession s_session(s_flash, s_hasher);
SemaphoreHandle_t s_mutex = nullptr;
uint8_t s_transport = SRC_NONE;
volatile uint32_t s_rebootAtMs = 0;
bool s_pendingVerify = false;
bool s_markedValid = false;

bool lockFor(TickType_t ticks) {
    return s_mutex != nullptr && xSemaphoreTake(s_mutex, ticks) == pdTRUE;
}

void unlock() {
    g_otaActive = s_session.active();
    xSemaphoreGive(s_mutex);
}

const TickType_t LOCK_TICKS = pdMS_TO_TICKS(200);

}  // namespace

void otaManagerBegin() {
    s_mutex = xSemaphoreCreateMutex();
    s_session.setEventRing(&g_events);

    const esp_partition_t* running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK) {
        s_pendingVerify = (state == ESP_OTA_IMG_PENDING_VERIFY);
    }
    const esp_partition_t* next = esp_ota_get_next_update_partition(nullptr);
    LOG_INFO(TAG, "Running %s%s, next slot %s (%lu KB)",
             running ? running->label : "?", s_pendingVerify ? " (PENDING VERIFY)" : "",
             next ? next->label : "none", next ? (unsigned long)(next->size / 1024) : 0UL);
}

uint8_t otaBegin(uint32_t size, const uint8_t sha256[32], uint8_t source, uint8_t transport) {
    if (!lockFor(LOCK_TICKS)) {
        return ST_BUSY;
    }
    uint8_t st = s_session.begin(size, sha256, source, robotIsIdle(), millis());
    if (st == ST_OK) {
        s_transport = transport;
        LOG_INFO(TAG, "OTA started: %lu bytes via %s", (unsigned long)size,
                 transport == SRC_BLE ? "BLE link" : "WiFi");
    } else {
        LOG_WARN(TAG, "OTA begin refused (status %u)", st);
    }
    unlock();
    return st;
}

uint8_t otaData(uint8_t transport, uint32_t offset, const uint8_t* data, size_t len, uint32_t* received) {
    if (!lockFor(LOCK_TICKS)) {
        *received = 0;
        return ST_BUSY;
    }
    uint8_t st;
    if (s_session.active() && s_transport != transport) {
        st = ST_NOT_ALLOWED;  // someone else's session
    } else {
        st = s_session.data(offset, data, len, millis());
    }
    *received = s_session.received();
    unlock();
    return st;
}

uint8_t otaEnd(uint8_t transport) {
    if (!lockFor(LOCK_TICKS)) {
        return ST_BUSY;
    }
    uint8_t st;
    if (s_session.active() && s_transport != transport) {
        st = ST_NOT_ALLOWED;
    } else {
        st = s_session.end(millis());
    }
    unlock();
    if (st == ST_OK) {
        LOG_INFO(TAG, "OTA image verified (SHA-256 ok), rebooting into it");
        otaScheduleReboot(500);
    } else {
        LOG_ERROR(TAG, "OTA end failed (status %u), staying on current firmware", st);
    }
    return st;
}

void otaAbort(uint8_t transport, uint8_t status) {
    if (!lockFor(portMAX_DELAY)) {
        return;
    }
    if (s_session.active() && s_transport == transport) {
        s_session.abort(status, millis());
        LOG_WARN(TAG, "OTA aborted (status %u)", status);
    }
    unlock();
}

void otaAbortTransport(uint8_t transport) {
    otaAbort(transport, ST_NOT_CONNECTED);
}

void otaScheduleReboot(uint32_t delayMs) {
    uint32_t at = (uint32_t)millis() + delayMs;
    s_rebootAtMs = at ? at : 1;
}

void otaService() {
    uint32_t now = (uint32_t)millis();

    // Inactivity timeout. Try-lock: never stall the loop behind a flash write.
    if (s_mutex != nullptr && xSemaphoreTake(s_mutex, 0) == pdTRUE) {
        if (s_session.tick(now)) {
            LOG_WARN(TAG, "OTA aborted: no data for %lu ms", (unsigned long)OtaSession::TIMEOUT_MS);
        }
        unlock();
    }

    if (s_rebootAtMs != 0 && (int32_t)(now - s_rebootAtMs) >= 0) {
        armStopMotors("Reboot");
        LOG_INFO(TAG, "Rebooting...");
        Serial.flush();
        esp_restart();
    }

    if (s_pendingVerify && !s_markedValid && now >= OTA_HEALTHY_MS) {
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        s_markedValid = true;
        s_pendingVerify = false;
        LOG_INFO(TAG, "New firmware marked valid after %lu ms healthy run (%s)",
                 (unsigned long)now, esp_err_to_name(err));
    }
}

uint8_t otaInfoState() {
    if (g_otaActive) {
        return 2;
    }
    return s_pendingVerify ? 1 : 0;
}

const char* otaRunningPartition() {
    const esp_partition_t* running = esp_ota_get_running_partition();
    return running ? running->label : "?";
}
