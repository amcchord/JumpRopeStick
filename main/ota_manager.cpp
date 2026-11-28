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

// mbedtls_sha256_free releases the SHA hardware; every started context is
// freed exactly once (finish or abort).
class MbedSha256 : public OtaHasher {
public:
    void start() override {
        abort();
        mbedtls_sha256_init(&_ctx);
        mbedtls_sha256_starts(&_ctx, 0);
        _active = true;
    }
    void update(const uint8_t* data, size_t len) override {
        if (_active) {
            mbedtls_sha256_update(&_ctx, data, len);
        }
    }
    void finish(uint8_t out[32]) override {
        if (_active) {
            mbedtls_sha256_finish(&_ctx, out);
            mbedtls_sha256_free(&_ctx);
            _active = false;
        } else {
            memset(out, 0, 32);
        }
    }
    void abort() override {
        if (_active) {
            mbedtls_sha256_free(&_ctx);
            _active = false;
        }
    }

private:
    mbedtls_sha256_context _ctx;
    bool _active = false;
};

EspOtaFlash s_flash;
MbedSha256 s_hasher;
OtaSession s_session(s_flash, s_hasher);
SemaphoreHandle_t s_mutex = nullptr;

// OTA mode bookkeeping. g_otaActive (robot_control) is true from a
// successful prepare until the session fails/aborts, or until the reboot
// after a successful OTA_END.
uint8_t s_transport = SRC_NONE;
volatile bool s_beginPending = false;  // prepared, esp_ota_begin not called yet
uint32_t s_preparedAtMs = 0;
volatile uint32_t s_rebootAtMs = 0;
volatile uint8_t s_pendingAbortMask = 0;  // bit per transport, deferred aborts
bool s_pendingVerify = false;
bool s_markedValid = false;
uint32_t s_lastMarkTryMs = 0;

const uint32_t BEGIN_HANDOFF_TIMEOUT_MS = 2000;

// WiFi begin hand-off (httpd -> loop)
enum HandoffState : uint8_t { HO_IDLE = 0, HO_PENDING, HO_DONE };
volatile uint8_t s_handoff = HO_IDLE;
volatile uint8_t s_handoffResult = ST_OK;
SemaphoreHandle_t s_handoffDone = nullptr;
portMUX_TYPE s_handoffMux = portMUX_INITIALIZER_UNLOCKED;

bool lockFor(TickType_t ticks) {
    return s_mutex != nullptr && xSemaphoreTake(s_mutex, ticks) == pdTRUE;
}

// Recompute OTA mode, then release the session lock.
void unlock() {
    g_otaActive = s_beginPending || s_session.active() || s_rebootAtMs != 0;
    xSemaphoreGive(s_mutex);
}

// CPU1 only, caller holds the lock.
uint8_t prepareLocked(uint8_t transport) {
    if (s_rebootAtMs != 0) {
        return ST_BUSY;  // post-OTA reboot pending
    }
    if (s_beginPending || s_session.active()) {
        return ST_BUSY;  // a session (or its prepare) exists
    }
    if (!robotMotionIdle()) {
        return ST_NOT_ALLOWED;
    }
    robotPrepareForOta();
    s_transport = transport;
    s_beginPending = true;
    s_preparedAtMs = (uint32_t)millis();
    g_otaActive = true;
    return ST_OK;
}

// Caller holds the lock and a prepare for `transport` succeeded.
uint8_t beginLocked(uint32_t size, const uint8_t sha256[32], uint8_t source, uint8_t transport) {
    if (!s_beginPending || s_transport != transport) {
        return ST_BUSY;
    }
    s_beginPending = false;
    uint8_t st = s_session.begin(size, sha256, source, true, (uint32_t)millis());
    if (st == ST_OK) {
        LOG_INFO(TAG, "OTA started: %lu bytes via %s", (unsigned long)size,
                 transport == SRC_BLE ? "BLE link" : "WiFi");
    } else {
        LOG_WARN(TAG, "OTA begin failed (status %u)", st);
    }
    return st;
}

uint8_t dataLocked(uint8_t transport, uint32_t offset, const uint8_t* data, size_t len, uint32_t* received) {
    uint8_t st;
    if (s_session.active() && s_transport != transport) {
        st = ST_NOT_ALLOWED;  // someone else's session
    } else {
        st = s_session.data(offset, data, len, (uint32_t)millis());
    }
    *received = s_session.received();
    return st;
}

uint8_t endLocked(uint8_t transport) {
    if (s_session.active() && s_transport != transport) {
        return ST_NOT_ALLOWED;
    }
    uint8_t st = s_session.end((uint32_t)millis());
    if (st == ST_OK) {
        LOG_INFO(TAG, "OTA image verified (SHA-256 ok), rebooting into it");
        otaScheduleReboot(500);
    } else {
        LOG_ERROR(TAG, "OTA end failed (status %u), staying on current firmware", st);
    }
    return st;
}

void abortLocked(uint8_t transport, uint8_t status) {
    if (s_beginPending && s_transport == transport) {
        s_beginPending = false;
    }
    if (s_session.active() && s_transport == transport) {
        s_session.abort(status, (uint32_t)millis());
        LOG_WARN(TAG, "OTA aborted (status %u)", status);
    }
}

const TickType_t HTTP_LOCK_TICKS = pdMS_TO_TICKS(2000);

}  // namespace

void otaManagerBegin() {
    s_mutex = xSemaphoreCreateMutex();
    s_handoffDone = xSemaphoreCreateBinary();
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

// ---------------------------------------------------------------------------
// Link (CPU1): never block on the lock
// ---------------------------------------------------------------------------

uint8_t otaLinkBegin(uint8_t transport, uint32_t size, const uint8_t sha256[32]) {
    if (!lockFor(0)) {
        return ST_BUSY;
    }
    uint8_t st = prepareLocked(transport);
    if (st == ST_OK) {
        st = beginLocked(size, sha256, OTA_SRC_LINK, transport);
    }
    unlock();
    return st;
}

uint8_t otaLinkData(uint8_t transport, uint32_t offset, const uint8_t* data, size_t len, uint32_t* received) {
    if (!lockFor(0)) {
        *received = s_session.received();
        return ST_BUSY;
    }
    uint8_t st = dataLocked(transport, offset, data, len, received);
    unlock();
    return st;
}

uint8_t otaLinkEnd(uint8_t transport) {
    if (!lockFor(0)) {
        return ST_BUSY;
    }
    uint8_t st = endLocked(transport);
    unlock();
    return st;
}

void otaLinkAbort(uint8_t transport, uint8_t status) {
    if (!lockFor(0)) {
        s_pendingAbortMask = (uint8_t)(s_pendingAbortMask | (1u << transport));
        return;
    }
    abortLocked(transport, status);
    unlock();
}

void otaAbortTransport(uint8_t transport) {
    otaLinkAbort(transport, ST_NOT_CONNECTED);
}

// ---------------------------------------------------------------------------
// POST /api/ota (httpd task)
// ---------------------------------------------------------------------------

uint8_t otaHttpBegin(uint32_t size, const uint8_t sha256[32]) {
    if (s_handoffDone == nullptr) {
        return ST_FAILED;
    }
    // Hand the prepare (idle check, motors off, wheels neutral) to the loop.
    xSemaphoreTake(s_handoffDone, 0);
    portENTER_CRITICAL(&s_handoffMux);
    s_handoff = HO_PENDING;
    portEXIT_CRITICAL(&s_handoffMux);
    if (xSemaphoreTake(s_handoffDone, pdMS_TO_TICKS(1000)) != pdTRUE) {
        bool cancelled = false;
        portENTER_CRITICAL(&s_handoffMux);
        if (s_handoff == HO_PENDING) {
            s_handoff = HO_IDLE;
            cancelled = true;
        }
        portEXIT_CRITICAL(&s_handoffMux);
        if (cancelled) {
            LOG_WARN(TAG, "WiFi OTA refused: control loop did not respond");
            return ST_BUSY;
        }
        xSemaphoreTake(s_handoffDone, portMAX_DELAY);
    }
    uint8_t st = s_handoffResult;
    s_handoff = HO_IDLE;
    if (st != ST_OK) {
        LOG_WARN(TAG, "WiFi OTA refused (status %u)", st);
        return st;
    }
    if (!lockFor(HTTP_LOCK_TICKS)) {
        return ST_BUSY;  // the loop expires the reservation
    }
    st = beginLocked(size, sha256, OTA_SRC_WIFI, SRC_WIFI);
    unlock();
    return st;
}

uint8_t otaHttpData(uint32_t offset, const uint8_t* data, size_t len, uint32_t* received) {
    if (!lockFor(HTTP_LOCK_TICKS)) {
        *received = 0;
        return ST_BUSY;
    }
    uint8_t st = dataLocked(SRC_WIFI, offset, data, len, received);
    unlock();
    return st;
}

uint8_t otaHttpEnd() {
    if (!lockFor(HTTP_LOCK_TICKS)) {
        return ST_BUSY;
    }
    uint8_t st = endLocked(SRC_WIFI);
    unlock();
    return st;
}

void otaHttpAbort(uint8_t status) {
    if (!lockFor(portMAX_DELAY)) {
        return;
    }
    abortLocked(SRC_WIFI, status);
    unlock();
}

// ---------------------------------------------------------------------------
// Loop upkeep
// ---------------------------------------------------------------------------

void otaScheduleReboot(uint32_t delayMs) {
    // Input stays blocked (OTA mode) for the last moments before the reboot.
    uint32_t at = (uint32_t)millis() + delayMs;
    s_rebootAtMs = at ? at : 1;
    g_otaActive = true;
}

bool otaRebootPending() {
    return s_rebootAtMs != 0;
}

void otaService() {
    uint32_t now = (uint32_t)millis();

    // WiFi begin hand-off: the loop decides with its own state.
    portENTER_CRITICAL(&s_handoffMux);
    bool handoff = (s_handoff == HO_PENDING);
    portEXIT_CRITICAL(&s_handoffMux);
    if (handoff) {
        uint8_t st = ST_BUSY;
        if (lockFor(0)) {
            st = prepareLocked(SRC_WIFI);
            unlock();
        }
        s_handoffResult = st;
        portENTER_CRITICAL(&s_handoffMux);
        s_handoff = HO_DONE;
        portEXIT_CRITICAL(&s_handoffMux);
        xSemaphoreGive(s_handoffDone);
    }

    // Try-lock only: never stall the loop behind a flash write.
    if (s_mutex != nullptr && xSemaphoreTake(s_mutex, 0) == pdTRUE) {
        uint8_t mask = s_pendingAbortMask;
        if (mask) {
            s_pendingAbortMask = 0;
            for (uint8_t t = 0; t < 8; t++) {
                if (mask & (1u << t)) {
                    abortLocked(t, ST_NOT_CONNECTED);
                }
            }
        }
        if (s_beginPending && (now - s_preparedAtMs) > BEGIN_HANDOFF_TIMEOUT_MS) {
            s_beginPending = false;  // prepared but never begun
            LOG_WARN(TAG, "OTA prepare expired");
        }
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

    // Confirm a new image only after a healthy run and only while nothing
    // moves (it writes otadata). Retry once a second until it succeeds.
    if (s_pendingVerify && !s_markedValid && now >= OTA_HEALTHY_MS && !g_otaActive && robotIsIdle() &&
        robotMotionIdle() && (now - s_lastMarkTryMs) >= 1000) {
        s_lastMarkTryMs = now;
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        if (err == ESP_OK) {
            s_markedValid = true;
            s_pendingVerify = false;
            LOG_INFO(TAG, "New firmware marked valid after %lu ms healthy run", (unsigned long)now);
        } else {
            LOG_WARN(TAG, "Marking firmware valid failed (%s), will retry", esp_err_to_name(err));
        }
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
