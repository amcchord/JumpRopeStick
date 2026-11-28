#pragma once

// =============================================================================
// Robot platform glue for the portable core (main/core, jrs::robot)
// =============================================================================
//   - PortMuxLock: Lockable backed by a FreeRTOS spinlock (critical section)
//   - psramAlloc(): large buffers in PSRAM with a smaller internal fallback
//   - g_params: the runtime parameter registry (+ NVS store, SettingsManager
//     proxies for motor speed / accel / current)
// =============================================================================

#include <Arduino.h>
#include <freertos/FreeRTOS.h>

#include "robot_lock.h"
#include "robot_params.h"

class PortMuxLock : public jrs::robot::Lockable {
public:
    PortMuxLock() { portMUX_INITIALIZE(&_mux); }
    void lock() override { portENTER_CRITICAL(&_mux); }
    void unlock() override { portEXIT_CRITICAL(&_mux); }

private:
    portMUX_TYPE _mux;
};

// Allocate `bytes` from PSRAM; if that fails, try `fallbackBytes` from the
// internal heap (0 = no fallback). Returns nullptr if both fail. *gotBytes
// (optional) receives the size actually allocated.
void* psramAlloc(size_t bytes, size_t fallbackBytes, size_t* gotBytes, const char* what);

// ---------------------------------------------------------------------------
// Runtime params
// ---------------------------------------------------------------------------
extern jrs::robot::ParamRegistry g_params;

// Install proxies and load persisted values (call after NVS is available and
// before the modules that read params start).
void paramsBegin();

// PARAM_STORE: PSTORE_SAVE / PSTORE_LOAD / PSTORE_DEFAULTS -> jrs::Status.
// The caller checks that persisting is safe (no flash writes while motors run).
uint8_t paramsStore(uint8_t op);

inline float paramF(jrs::robot::ParamId id) { return g_params.get(id); }
inline long paramI(jrs::robot::ParamId id) { return g_params.getInt(id); }
