// Tests for the runtime parameter registry (main/core/robot_params.*).
#include <cmath>
#include <map>
#include <set>
#include <string>

#include "../../main/config.h"
#include "jrs/protocol.h"
#include "minitest.h"
#include "robot_params.h"

using namespace jrs;
using namespace jrs::robot;

namespace {

class MapStore : public ParamStore {
public:
    std::map<std::string, float> data;
    int begins = 0;
    bool lastWrite = false;
    bool begin(bool write) override {
        begins++;
        lastWrite = write;
        return true;
    }
    void end() override {}
    bool loadFloat(const char* key, float* out) override {
        auto it = data.find(key);
        if (it == data.end()) return false;
        *out = it->second;
        return true;
    }
    bool saveFloat(const char* key, float v) override {
        data[key] = v;
        return true;
    }
};

float g_proxyValue = 25.0f;
int g_proxySets = 0;
float proxyGet() { return g_proxyValue; }
void proxySet(float v) {
    g_proxySets++;
    g_proxyValue = v;
}

}  // namespace

TEST(params_ids_are_dense_stable_and_unique) {
    CHECK_EQ(ParamRegistry::count(), (uint16_t)(P_END - 1));
    std::set<std::string> names;
    for (uint16_t i = 0; i < ParamRegistry::count(); i++) {
        const ParamDef* d = ParamRegistry::defByIndex(i);
        CHECK(d != nullptr);
        CHECK_EQ(d->id, (uint16_t)(i + 1));
        CHECK(ParamRegistry::defById(d->id) == d);
        CHECK(strlen(d->name) < sizeof(ParamValuePayload::name));
        CHECK(strlen(d->unit) < sizeof(ParamValuePayload::unit));
        CHECK(names.insert(d->name).second);
        CHECK(d->min <= d->def && d->def <= d->max);
        CHECK(ParamRegistry::defByName(d->name) == d);
    }
    CHECK(ParamRegistry::defById(0) == nullptr);
    CHECK(ParamRegistry::defById(P_END) == nullptr);
    CHECK(ParamRegistry::defByName("nope") == nullptr);
}

TEST(params_pinned_ids_never_change) {
    // Append-only contract: these ids are used by host tools and saved in NVS.
    CHECK_EQ(ParamRegistry::defByName("nd.kp")->id, 1);
    CHECK_EQ(ParamRegistry::defByName("nd.offset_r")->id, 22);
    CHECK_EQ(ParamRegistry::defByName("sr.prep_pos")->id, 23);
    CHECK_EQ(ParamRegistry::defByName("drive.expo")->id, 27);
    CHECK_EQ(ParamRegistry::defByName("link.lease_ms")->id, 31);
    CHECK_EQ(ParamRegistry::defByName("telem.divider")->id, 32);
    CHECK_EQ(ParamRegistry::defByName("wifi.enabled")->id, 33);
    CHECK_EQ(ParamRegistry::defByName("motor.current")->id, 36);
    CHECK_EQ(ParamRegistry::defByName("link.holdoff_ms")->id, 37);
    CHECK_EQ(ParamRegistry::defByName("link.arm_limit_rad")->id, 38);
    CHECK_EQ(ParamRegistry::defByName("nd.legacy_rate")->id, 39);
}

TEST(params_defaults_equal_config_h) {
    ParamRegistry p;
    CHECK_EQ(p.get(P_ND_KP), ND_PID_KP);
    CHECK_EQ(p.get(P_ND_KI), ND_PID_KI);
    CHECK_EQ(p.get(P_ND_KD), ND_PID_KD);
    CHECK_EQ(p.get(P_ND_OUT_LIMIT), ND_PID_OUTPUT_LIMIT);
    CHECK_EQ(p.get(P_ND_I_LIMIT), ND_PID_INTEGRAL_LIMIT);
    CHECK_EQ(p.get(P_ND_MIN_SENS), ND_MIN_SENSITIVITY);
    CHECK_EQ(p.get(P_ND_MAX_ARM_OFFSET), ND_MAX_ARM_OFFSET);
    CHECK_EQ(p.get(P_ND_SETPOINT_RAD), ND_PITCH_SETPOINT);
    CHECK_EQ(p.get(P_ND_RAMP_MS), (float)ND_ARM_RAMP_MS);
    CHECK_EQ(p.get(P_ND_RAMP_GATE_DEG), ND_RAMP_ERROR_GATE_DEG);
    CHECK_EQ(p.get(P_ND_TIP_L), ND_TIP_LEFT);
    CHECK_EQ(p.get(P_ND_TIP_R), ND_TIP_RIGHT);
    CHECK_EQ(p.get(P_ND_BAL_L), ND_BALANCE_LEFT);
    CHECK_EQ(p.get(P_ND_BAL_R), ND_BALANCE_RIGHT);
    CHECK_EQ(p.get(P_ND_SETTLE_MS), (float)ND_TIP_SETTLE_MS);
    CHECK_EQ(p.get(P_ND_TIP_TIMEOUT_MS), (float)ND_TIP_TIMEOUT_MS);
    CHECK_EQ(p.get(P_ND_ENGAGE_DEG), ND_PITCH_ENGAGED_DEG);
    CHECK_EQ(p.getInt(P_ND_CONFIRM_COUNT), (long)ND_PITCH_CONFIRM_COUNT);
    CHECK_EQ(p.get(P_ND_LOST_DEG), ND_PITCH_LOST_DEG);
    CHECK_EQ(p.get(P_ND_EXIT_MS), (float)ND_EXIT_MS);
    CHECK_EQ(p.get(P_ND_OFFSET_L), 0.0f);
    CHECK_EQ(p.get(P_ND_OFFSET_R), 0.0f);
    CHECK_EQ(p.get(P_SR_PREP_POS), SELF_RIGHT_PREP_POS);
    CHECK_EQ(p.get(P_SR_PUSH_POS), SELF_RIGHT_PUSH_POS);
    CHECK_EQ(p.get(P_SR_PREP_MS), (float)SELF_RIGHT_PREP_MS);
    CHECK_EQ(p.get(P_SR_PUSH_MS), (float)SELF_RIGHT_PUSH_MS);
    CHECK_EQ(p.get(P_DRIVE_EXPO), DRIVE_EXPO);
    CHECK_EQ(p.get(P_DRIVE_SLOW_SCALE), DRIVE_SLOW_MODE_SCALE);
    CHECK_EQ(p.get(P_DRIVE_SMOOTHING), DRIVE_SMOOTHING);
    CHECK_EQ(p.get(P_STICK_MAX_JOG), STICK_MAX_JOG_RAD_S);
    CHECK_EQ(p.getInt(P_LINK_LEASE_MS), 500L);
    CHECK_EQ(p.getInt(P_TELEM_DIVIDER), 2L);
    CHECK_EQ(p.getInt(P_WIFI_ENABLED), 1L);
    CHECK_EQ(p.get(P_MOTOR_SPEED), MOTOR_SPEED_LIMIT);
    CHECK_EQ(p.get(P_MOTOR_ACCEL), MOTOR_PP_ACCELERATION);
    CHECK_EQ(p.get(P_MOTOR_CURRENT), MOTOR_CURRENT_LIMIT);
    CHECK_EQ(p.getInt(P_LINK_HOLDOFF_MS), 2000L);
    CHECK_EQ(p.get(P_LINK_ARM_LIMIT), 6.5f);
    CHECK_EQ(p.getInt(P_ND_LEGACY_RATE), 0L);  // controller math per 100 Hz IMU tick
}

TEST(params_set_clamps_rounds_and_rejects) {
    ParamRegistry p;
    float applied = 0;
    CHECK_EQ(p.set(P_ND_KP, 1.25f, &applied), ST_OK);
    CHECK_EQ(applied, 1.25f);
    CHECK_EQ(p.get(P_ND_KP), 1.25f);

    const ParamDef* d = ParamRegistry::defById(P_ND_KP);
    CHECK_EQ(p.set(P_ND_KP, 1e6f, &applied), ST_OK);
    CHECK_EQ(applied, d->max);
    CHECK_EQ(p.set(P_ND_KP, -5.0f, &applied), ST_OK);
    CHECK_EQ(applied, d->min);

    // integer params are rounded
    CHECK_EQ(p.set(P_ND_CONFIRM_COUNT, 7.6f, &applied), ST_OK);
    CHECK_EQ(applied, 8.0f);
    CHECK_EQ(p.getInt(P_ND_CONFIRM_COUNT), 8L);
    CHECK_EQ(p.set(P_ND_CONFIRM_COUNT, 0.0f, &applied), ST_OK);  // min is 1
    CHECK_EQ(applied, 1.0f);

    // NaN / inf rejected, value unchanged
    float before = p.get(P_ND_KD);
    CHECK_EQ(p.set(P_ND_KD, NAN, &applied), ST_BAD_ARG);
    CHECK_EQ(p.set(P_ND_KD, INFINITY, &applied), ST_BAD_ARG);
    CHECK_EQ(p.get(P_ND_KD), before);

    CHECK_EQ(p.set(0, 1.0f), ST_UNKNOWN_PARAM);
    CHECK_EQ(p.set(P_END, 1.0f), ST_UNKNOWN_PARAM);
    CHECK_EQ(p.get(9999), 0.0f);
}

TEST(params_change_counter_and_defaults) {
    ParamRegistry p;
    uint32_t c0 = p.changeCounter();
    p.set(P_DRIVE_EXPO, 0.2f);
    CHECK(p.changeCounter() != c0);
    p.set(P_ND_TIP_L, -4.0f);
    p.resetDefaults();
    CHECK_EQ(p.get(P_DRIVE_EXPO), DRIVE_EXPO);
    CHECK_EQ(p.get(P_ND_TIP_L), ND_TIP_LEFT);
}

TEST(params_save_load_only_on_request) {
    ParamRegistry p;
    MapStore store;
    p.set(P_ND_KP, 2.5f);
    p.set(P_TELEM_DIVIDER, 5.0f);
    CHECK(store.data.empty());  // set() never persists
    CHECK(p.save(store));
    CHECK(store.lastWrite);
    CHECK_EQ(store.data["p1"], 2.5f);
    CHECK_EQ(store.data["p32"], 5.0f);

    ParamRegistry q;
    CHECK_EQ(q.get(P_ND_KP), ND_PID_KP);
    // out-of-range stored value is clamped on load; missing keys -> default
    store.data["p2"] = 1e9f;
    store.data.erase("p3");
    CHECK(q.load(store));
    CHECK_EQ(q.get(P_ND_KP), 2.5f);
    CHECK_EQ(q.getInt(P_TELEM_DIVIDER), 5L);
    CHECK_EQ(q.get(P_ND_KI), ParamRegistry::defById(P_ND_KI)->max);
    CHECK_EQ(q.get(P_ND_KD), ND_PID_KD);
}

TEST(params_proxies_forward_to_owner) {
    ParamRegistry p;
    g_proxyValue = 25.0f;
    g_proxySets = 0;
    p.setProxy(P_MOTOR_SPEED, proxyGet, proxySet);
    CHECK(p.isProxy(P_MOTOR_SPEED));
    CHECK(!p.isProxy(P_ND_KP));
    CHECK_EQ(p.get(P_MOTOR_SPEED), 25.0f);
    g_proxyValue = 12.0f;  // changed by the owner (web settings page)
    CHECK_EQ(p.get(P_MOTOR_SPEED), 12.0f);

    float applied = 0;
    CHECK_EQ(p.set(P_MOTOR_SPEED, 999.0f, &applied), ST_OK);
    CHECK_EQ(g_proxySets, 1);
    CHECK_EQ(applied, 50.0f);  // clamped before forwarding
    CHECK_EQ(g_proxyValue, 50.0f);

    // proxies are not written to the param store (owner persists them)
    MapStore store;
    p.save(store);
    CHECK(store.data.find("p34") == store.data.end());
    p.resetDefaults();
    CHECK_EQ(g_proxyValue, MOTOR_SPEED_LIMIT);
}

TEST(params_key_format) {
    char k[8];
    paramKey(1, k, sizeof(k));
    CHECK(strcmp(k, "p1") == 0);
    paramKey(37, k, sizeof(k));
    CHECK(strcmp(k, "p37") == 0);
}
