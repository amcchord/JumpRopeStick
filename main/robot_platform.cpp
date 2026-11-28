// =============================================================================
// Robot platform glue - Implementation
// =============================================================================

#include "robot_platform.h"
#include "debug_log.h"
#include "settings_manager.h"
#include "jrs/protocol.h"

#include <Preferences.h>
#include <esp_heap_caps.h>

using namespace jrs;
using namespace jrs::robot;

static const char* TAG = "Platform";

extern SettingsManager g_settingsManager;

// ---------------------------------------------------------------------------
// PSRAM allocation
// ---------------------------------------------------------------------------

void* psramAlloc(size_t bytes, size_t fallbackBytes, size_t* gotBytes, const char* what) {
    void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t got = bytes;
    if (p == nullptr && fallbackBytes > 0) {
        p = heap_caps_malloc(fallbackBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        got = fallbackBytes;
        if (p != nullptr) {
            LOG_WARN(TAG, "%s: PSRAM alloc of %u B failed, using %u B internal",
                     what, (unsigned)bytes, (unsigned)fallbackBytes);
        }
    }
    if (p == nullptr) {
        got = 0;
        LOG_ERROR(TAG, "%s: allocation failed", what);
    } else {
        memset(p, 0, got);
    }
    if (gotBytes) {
        *gotBytes = got;
    }
    return p;
}

// ---------------------------------------------------------------------------
// Params
// ---------------------------------------------------------------------------

ParamRegistry g_params;

namespace {

// Separate NVS namespace from SettingsManager ("settings") and motor roles
// ("motors"). Keys are "p<id>".
class NvsParamStore : public ParamStore {
public:
    bool begin(bool write) override { return _prefs.begin("jrsparams", !write); }
    void end() override { _prefs.end(); }
    bool loadFloat(const char* key, float* out) override {
        if (!_prefs.isKey(key)) {
            return false;
        }
        *out = _prefs.getFloat(key, 0.0f);
        return true;
    }
    bool saveFloat(const char* key, float value) override { return _prefs.putFloat(key, value) == sizeof(float); }

private:
    Preferences _prefs;
};

NvsParamStore s_store;

// Motor tuning lives in SettingsManager (also edited by the web settings
// page). Link changes apply immediately but are only written to NVS on
// PARAM_STORE SAVE.
float getMotorSpeed() { return g_settingsManager.getMotorSpeedLimit(); }
void setMotorSpeed(float v) { g_settingsManager.setMotorSpeedLimit(v, false); }
float getMotorAccel() { return g_settingsManager.getMotorAcceleration(); }
void setMotorAccel(float v) { g_settingsManager.setMotorAcceleration(v, false); }
float getMotorCurrent() { return g_settingsManager.getMotorCurrentLimit(); }
void setMotorCurrent(float v) { g_settingsManager.setMotorCurrentLimit(v, false); }

}  // namespace

void paramsBegin() {
    g_params.setProxy(P_MOTOR_SPEED, getMotorSpeed, setMotorSpeed);
    g_params.setProxy(P_MOTOR_ACCEL, getMotorAccel, setMotorAccel);
    g_params.setProxy(P_MOTOR_CURRENT, getMotorCurrent, setMotorCurrent);
    if (g_params.load(s_store)) {
        LOG_INFO(TAG, "Params loaded from NVS (%u params)", (unsigned)ParamRegistry::count());
    } else {
        LOG_INFO(TAG, "No saved params, using defaults (%u params)", (unsigned)ParamRegistry::count());
    }
}

uint8_t paramsStore(uint8_t op) {
    switch (op) {
        case PSTORE_SAVE: {
            bool ok = g_params.save(s_store);
            g_settingsManager.save();
            LOG_INFO(TAG, "Params saved to NVS (%s)", ok ? "ok" : "FAILED");
            return ok ? ST_OK : ST_FAILED;
        }
        case PSTORE_LOAD:
            g_params.load(s_store);
            g_settingsManager.reload();
            LOG_INFO(TAG, "Params reloaded from NVS");
            return ST_OK;
        case PSTORE_DEFAULTS:
            g_params.resetDefaults();
            LOG_INFO(TAG, "Params reset to defaults (not saved)");
            return ST_OK;
        default:
            return ST_BAD_ARG;
    }
}
