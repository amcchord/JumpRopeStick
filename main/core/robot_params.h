// =============================================================================
// Runtime parameter registry (portable robot core, jrs::robot)
// =============================================================================
// Every runtime-tunable value has a stable numeric id, a dotted name, a unit,
// [min, max], a compiled default and flags (jrs::ParamFlags). Defaults are the
// historical config.h constants (config.h keeps the #defines as the defaults).
//
// RULES
//   * Ids are APPEND-ONLY: never renumber, never reuse. Add new params at the
//     end of ParamId and of the table in robot_params.cpp (id == index + 1).
//   * Values change only through set() (clamped to [min, max], integers
//     rounded). Nothing is persisted until save() (link PARAM_STORE SAVE).
//
// Thread model: values are 32-bit floats; reads and writes are single word
// accesses, so control code on either core may read them at any time.
// "Proxy" params (motor speed/accel/current) live in the existing
// SettingsManager and are forwarded through getter/setter hooks.
// =============================================================================
#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

namespace jrs {
namespace robot {

enum ParamId : uint16_t {
    P_NONE = 0,
    // Nose-down balance (X button)
    P_ND_KP = 1,
    P_ND_KI = 2,
    P_ND_KD = 3,
    P_ND_OUT_LIMIT = 4,
    P_ND_I_LIMIT = 5,
    P_ND_MIN_SENS = 6,
    P_ND_MAX_ARM_OFFSET = 7,
    P_ND_SETPOINT_RAD = 8,
    P_ND_RAMP_MS = 9,
    P_ND_RAMP_GATE_DEG = 10,
    P_ND_TIP_L = 11,
    P_ND_TIP_R = 12,
    P_ND_BAL_L = 13,
    P_ND_BAL_R = 14,
    P_ND_SETTLE_MS = 15,
    P_ND_TIP_TIMEOUT_MS = 16,
    P_ND_ENGAGE_DEG = 17,
    P_ND_CONFIRM_COUNT = 18,
    P_ND_LOST_DEG = 19,
    P_ND_EXIT_MS = 20,
    P_ND_OFFSET_L = 21,
    P_ND_OFFSET_R = 22,
    // Self-right (Select button)
    P_SR_PREP_POS = 23,
    P_SR_PUSH_POS = 24,
    P_SR_PREP_MS = 25,
    P_SR_PUSH_MS = 26,
    // Drive / stick shaping
    P_DRIVE_EXPO = 27,
    P_DRIVE_SLOW_SCALE = 28,
    P_DRIVE_SMOOTHING = 29,
    P_STICK_MAX_JOG = 30,
    // Link / telemetry / WiFi
    P_LINK_LEASE_MS = 31,
    P_TELEM_DIVIDER = 32,
    P_WIFI_ENABLED = 33,
    // Motor tuning (proxies for SettingsManager)
    P_MOTOR_SPEED = 34,
    P_MOTOR_ACCEL = 35,
    P_MOTOR_CURRENT = 36,
    // Link human-override holdoff
    P_LINK_HOLDOFF_MS = 37,
    // Link ARM_TARGET range check (|target| must not exceed this)
    P_LINK_ARM_LIMIT = 38,
    // Nose-down controller rate: 0 = per 100 Hz IMU tick, 1 = every loop (pre-2026-11 behaviour)
    P_ND_LEGACY_RATE = 39,
    // ---- append new ids here ----
    P_END
};

constexpr uint16_t PARAM_COUNT = P_END - 1;

struct ParamDef {
    uint16_t id;
    const char* name;  // dotted, <= 23 chars (fits ParamValuePayload::name)
    const char* unit;  // <= 7 chars
    float min;
    float max;
    float def;
    uint8_t flags;  // jrs::ParamFlags
};

// Persistence backend (NVS on the robot, a map in tests).
class ParamStore {
public:
    virtual ~ParamStore() = default;
    virtual bool begin(bool write) = 0;
    virtual void end() = 0;
    virtual bool loadFloat(const char* key, float* out) = 0;
    virtual bool saveFloat(const char* key, float value) = 0;
};

using ParamGetter = float (*)();
using ParamSetter = void (*)(float);

class ParamRegistry {
public:
    ParamRegistry();

    // ---- Static table ------------------------------------------------------
    static uint16_t count() { return PARAM_COUNT; }
    static const ParamDef* defById(uint16_t id);
    static const ParamDef* defByIndex(size_t index);
    static const ParamDef* defByName(const char* name);

    // ---- Values ------------------------------------------------------------
    float get(uint16_t id) const;          // proxy-aware; 0 for unknown ids
    long getInt(uint16_t id) const;        // get() rounded to nearest
    float getDefault(uint16_t id) const;

    // Clamp/round `value` and apply it. Returns a jrs::Status code:
    // ST_OK, ST_UNKNOWN_PARAM, ST_NOT_ALLOWED (read-only), ST_BAD_ARG (NaN/inf).
    // `applied` receives the value actually stored.
    uint8_t set(uint16_t id, float value, float* applied = nullptr);

    // Reset every writable param to its compiled default (does not save).
    void resetDefaults();

    // Persist / restore every PF_PERSIST param that is not a proxy. Keys are
    // "p<id>" (NVS keys are limited to 15 chars; ids are stable).
    bool save(ParamStore& store) const;
    bool load(ParamStore& store);

    // Route a param through external getter/setter (both required).
    void setProxy(uint16_t id, ParamGetter getter, ParamSetter setter);
    bool isProxy(uint16_t id) const;

    // Incremented on every successful set()/resetDefaults()/load().
    uint32_t changeCounter() const { return _changes.load(std::memory_order_relaxed); }

    // Clamp + round helper (exposed for tests).
    static float sanitize(const ParamDef& d, float value);

private:
    volatile float _values[PARAM_COUNT];
    ParamGetter _getters[PARAM_COUNT];
    ParamSetter _setters[PARAM_COUNT];
    std::atomic<uint32_t> _changes{0};
};

// Build the NVS key for a param id ("p17"). `out` needs >= 8 bytes.
void paramKey(uint16_t id, char* out, size_t cap);

}  // namespace robot
}  // namespace jrs
