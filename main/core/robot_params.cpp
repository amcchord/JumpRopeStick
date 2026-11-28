// Runtime parameter registry (see robot_params.h).
#include "robot_params.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "jrs/protocol.h"

// config.h holds the historical tuning constants (pure #defines, no
// Arduino/ESP-IDF includes); they remain the compiled defaults.
#include "../config.h"

namespace jrs {
namespace robot {

namespace {

constexpr uint8_t F_P = PF_PERSIST;
constexpr uint8_t F_PI = PF_PERSIST | PF_INTEGER;
constexpr float POS_LIMIT = 12.566f;  // RobStride position range is +-4*pi rad

// Table order == id order (id == index + 1). APPEND ONLY.
const ParamDef PARAM_TABLE[PARAM_COUNT] = {
    // id                      name                  unit     min      max       default                  flags
    {P_ND_KP,             "nd.kp",              "",       0.0f,    20.0f,    ND_PID_KP,               F_P},
    {P_ND_KI,             "nd.ki",              "",       0.0f,    20.0f,    ND_PID_KI,               F_P},
    {P_ND_KD,             "nd.kd",              "",       0.0f,    20.0f,    ND_PID_KD,               F_P},
    {P_ND_OUT_LIMIT,      "nd.out_limit",       "rad",    0.0f,    3.2f,     ND_PID_OUTPUT_LIMIT,     F_P},
    {P_ND_I_LIMIT,        "nd.i_limit",         "rad*s",  0.0f,    3.2f,     ND_PID_INTEGRAL_LIMIT,   F_P},
    {P_ND_MIN_SENS,       "nd.min_sens",        "",       0.0f,    2.0f,     ND_MIN_SENSITIVITY,      F_P},
    {P_ND_MAX_ARM_OFFSET, "nd.max_arm_offset",  "rad",    0.0f,    3.2f,     ND_MAX_ARM_OFFSET,       F_P},
    {P_ND_SETPOINT_RAD,   "nd.setpoint_rad",    "rad",   -3.1416f, 3.1416f,  ND_PITCH_SETPOINT,       F_P},
    {P_ND_RAMP_MS,        "nd.ramp_ms",         "ms",     100.0f,  60000.0f, ND_ARM_RAMP_MS,          F_PI},
    {P_ND_RAMP_GATE_DEG,  "nd.ramp_gate_deg",   "deg",    0.0f,    180.0f,   ND_RAMP_ERROR_GATE_DEG,  F_P},
    {P_ND_TIP_L,          "nd.tip_l",           "rad",   -POS_LIMIT, POS_LIMIT, ND_TIP_LEFT,          F_P},
    {P_ND_TIP_R,          "nd.tip_r",           "rad",   -POS_LIMIT, POS_LIMIT, ND_TIP_RIGHT,         F_P},
    {P_ND_BAL_L,          "nd.bal_l",           "rad",   -POS_LIMIT, POS_LIMIT, ND_BALANCE_LEFT,      F_P},
    {P_ND_BAL_R,          "nd.bal_r",           "rad",   -POS_LIMIT, POS_LIMIT, ND_BALANCE_RIGHT,     F_P},
    {P_ND_SETTLE_MS,      "nd.settle_ms",       "ms",     0.0f,    10000.0f, ND_TIP_SETTLE_MS,        F_PI},
    {P_ND_TIP_TIMEOUT_MS, "nd.tip_timeout_ms",  "ms",     100.0f,  60000.0f, ND_TIP_TIMEOUT_MS,       F_PI},
    {P_ND_ENGAGE_DEG,     "nd.engage_deg",      "deg",    0.0f,    90.0f,    ND_PITCH_ENGAGED_DEG,    F_P},
    {P_ND_CONFIRM_COUNT,  "nd.confirm_count",   "",       1.0f,    1000.0f,  ND_PITCH_CONFIRM_COUNT,  F_PI},
    {P_ND_LOST_DEG,       "nd.lost_deg",        "deg",    0.0f,    90.0f,    ND_PITCH_LOST_DEG,       F_P},
    {P_ND_EXIT_MS,        "nd.exit_ms",         "ms",     100.0f,  20000.0f, ND_EXIT_MS,              F_PI},
    {P_ND_OFFSET_L,       "nd.offset_l",        "rad",   -3.2f,    3.2f,     0.0f,                    F_P},
    {P_ND_OFFSET_R,       "nd.offset_r",        "rad",   -3.2f,    3.2f,     0.0f,                    F_P},
    {P_SR_PREP_POS,       "sr.prep_pos",        "rad",   -POS_LIMIT, POS_LIMIT, SELF_RIGHT_PREP_POS,  F_P},
    {P_SR_PUSH_POS,       "sr.push_pos",        "rad",   -POS_LIMIT, POS_LIMIT, SELF_RIGHT_PUSH_POS,  F_P},
    {P_SR_PREP_MS,        "sr.prep_ms",         "ms",     0.0f,    10000.0f, SELF_RIGHT_PREP_MS,      F_PI},
    {P_SR_PUSH_MS,        "sr.push_ms",         "ms",     0.0f,    10000.0f, SELF_RIGHT_PUSH_MS,      F_PI},
    {P_DRIVE_EXPO,        "drive.expo",         "",       0.0f,    1.0f,     DRIVE_EXPO,              F_P},
    {P_DRIVE_SLOW_SCALE,  "drive.slow_scale",   "",       0.0f,    1.0f,     DRIVE_SLOW_MODE_SCALE,   F_P},
    {P_DRIVE_SMOOTHING,   "drive.smoothing",    "",       0.01f,   1.0f,     DRIVE_SMOOTHING,         F_P},
    {P_STICK_MAX_JOG,     "stick.max_jog",      "rad/s",  0.0f,    20.0f,    STICK_MAX_JOG_RAD_S,     F_P},
    {P_LINK_LEASE_MS,     "link.lease_ms",      "ms",     100.0f,  5000.0f,  500.0f,                  F_PI},
    {P_TELEM_DIVIDER,     "telem.divider",      "",       1.0f,    100.0f,   2.0f,                    F_PI},
    {P_WIFI_ENABLED,      "wifi.enabled",       "",       0.0f,    1.0f,     1.0f,                    F_PI},
    {P_MOTOR_SPEED,       "motor.speed",        "rad/s",  0.1f,    50.0f,    MOTOR_SPEED_LIMIT,       F_P},
    {P_MOTOR_ACCEL,       "motor.accel",        "rad/s2", 1.0f,    500.0f,   MOTOR_PP_ACCELERATION,   F_P},
    {P_MOTOR_CURRENT,     "motor.current",      "A",      0.5f,    40.0f,    MOTOR_CURRENT_LIMIT,     F_P},
    {P_LINK_HOLDOFF_MS,   "link.holdoff_ms",    "ms",     0.0f,    10000.0f, 2000.0f,                 F_PI},
    {P_LINK_ARM_LIMIT,    "link.arm_limit_rad", "rad",    0.0f,    POS_LIMIT, 6.5f,                   F_P},
    {P_ND_LEGACY_RATE,    "nd.legacy_rate",     "",       0.0f,    1.0f,     0.0f,                    F_PI},
};

}  // namespace

ParamRegistry::ParamRegistry() {
    for (uint16_t i = 0; i < PARAM_COUNT; i++) {
        _values[i] = PARAM_TABLE[i].def;
        _getters[i] = nullptr;
        _setters[i] = nullptr;
    }
}

const ParamDef* ParamRegistry::defById(uint16_t id) {
    if (id == 0 || id > PARAM_COUNT) {
        return nullptr;
    }
    return &PARAM_TABLE[id - 1];
}

const ParamDef* ParamRegistry::defByIndex(size_t index) {
    if (index >= PARAM_COUNT) {
        return nullptr;
    }
    return &PARAM_TABLE[index];
}

const ParamDef* ParamRegistry::defByName(const char* name) {
    if (name == nullptr) {
        return nullptr;
    }
    for (uint16_t i = 0; i < PARAM_COUNT; i++) {
        if (strcmp(PARAM_TABLE[i].name, name) == 0) {
            return &PARAM_TABLE[i];
        }
    }
    return nullptr;
}

float ParamRegistry::get(uint16_t id) const {
    if (id == 0 || id > PARAM_COUNT) {
        return 0.0f;
    }
    uint16_t i = id - 1;
    if (_getters[i] != nullptr) {
        return _getters[i]();
    }
    return _values[i];
}

long ParamRegistry::getInt(uint16_t id) const {
    return lroundf(get(id));
}

float ParamRegistry::getDefault(uint16_t id) const {
    const ParamDef* d = defById(id);
    return d ? d->def : 0.0f;
}

float ParamRegistry::sanitize(const ParamDef& d, float value) {
    if (value < d.min) {
        value = d.min;
    }
    if (value > d.max) {
        value = d.max;
    }
    if (d.flags & PF_INTEGER) {
        value = roundf(value);
    }
    return value;
}

uint8_t ParamRegistry::set(uint16_t id, float value, float* applied) {
    const ParamDef* d = defById(id);
    if (d == nullptr) {
        return ST_UNKNOWN_PARAM;
    }
    if (d->flags & PF_READONLY) {
        return ST_NOT_ALLOWED;
    }
    if (!isfinite(value)) {
        return ST_BAD_ARG;
    }
    float v = sanitize(*d, value);
    uint16_t i = id - 1;
    if (_setters[i] != nullptr) {
        _setters[i](v);
        v = (_getters[i] != nullptr) ? _getters[i]() : v;
    } else {
        _values[i] = v;
    }
    _changes.fetch_add(1, std::memory_order_relaxed);
    if (applied) {
        *applied = v;
    }
    return ST_OK;
}

void ParamRegistry::resetDefaults() {
    for (uint16_t i = 0; i < PARAM_COUNT; i++) {
        const ParamDef& d = PARAM_TABLE[i];
        if (d.flags & PF_READONLY) {
            continue;
        }
        if (_setters[i] != nullptr) {
            _setters[i](d.def);
        } else {
            _values[i] = d.def;
        }
    }
    _changes.fetch_add(1, std::memory_order_relaxed);
}

void paramKey(uint16_t id, char* out, size_t cap) {
    snprintf(out, cap, "p%u", (unsigned)id);
}

bool ParamRegistry::save(ParamStore& store) const {
    if (!store.begin(true)) {
        return false;
    }
    bool ok = true;
    char key[8];
    for (uint16_t i = 0; i < PARAM_COUNT; i++) {
        const ParamDef& d = PARAM_TABLE[i];
        if (!(d.flags & PF_PERSIST) || _setters[i] != nullptr) {
            continue;
        }
        paramKey(d.id, key, sizeof(key));
        ok = store.saveFloat(key, _values[i]) && ok;
    }
    store.end();
    return ok;
}

bool ParamRegistry::load(ParamStore& store) {
    if (!store.begin(false)) {
        return false;
    }
    char key[8];
    for (uint16_t i = 0; i < PARAM_COUNT; i++) {
        const ParamDef& d = PARAM_TABLE[i];
        if (!(d.flags & PF_PERSIST) || _setters[i] != nullptr) {
            continue;
        }
        paramKey(d.id, key, sizeof(key));
        float v;
        if (store.loadFloat(key, &v) && isfinite(v)) {
            _values[i] = sanitize(d, v);
        } else {
            _values[i] = d.def;
        }
    }
    store.end();
    _changes.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void ParamRegistry::setProxy(uint16_t id, ParamGetter getter, ParamSetter setter) {
    if (id == 0 || id > PARAM_COUNT || getter == nullptr || setter == nullptr) {
        return;
    }
    _getters[id - 1] = getter;
    _setters[id - 1] = setter;
}

bool ParamRegistry::isProxy(uint16_t id) const {
    if (id == 0 || id > PARAM_COUNT) {
        return false;
    }
    return _setters[id - 1] != nullptr;
}

}  // namespace robot
}  // namespace jrs
