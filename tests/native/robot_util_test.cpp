// Tests for small portable helpers (main/core/robot_util.*).
#include <cstring>

#include "jrs/telemetry_schema.h"
#include "minitest.h"
#include "robot_util.h"

using namespace jrs;
using namespace jrs::robot;

TEST(util_build_date) {
    char out[16];
    formatBuildDate("Nov 28 2026", out, sizeof(out));
    CHECK(strcmp(out, "2026-11-28") == 0);
    formatBuildDate("Jan  3 2025", out, sizeof(out));  // __DATE__ pads days with a space
    CHECK(strcmp(out, "2025-01-03") == 0);
    formatBuildDate("garbage", out, sizeof(out));
    CHECK(strcmp(out, "garbage") == 0);
    formatBuildDate(nullptr, out, sizeof(out));
    CHECK(strcmp(out, "") == 0);
}

TEST(util_ble_name) {
    const uint8_t addr[6] = {0x24, 0x0A, 0xC4, 0x12, 0x1A, 0x2B};
    char out[16];
    bleNameFromAddr(addr, out, sizeof(out));
    CHECK(strcmp(out, "JRS-1A2B") == 0);
}

TEST(util_compute_mode_priority) {
    using namespace telemetry;
    CHECK_EQ(computeMode(false, false, NDP_IDLE, SRP_IDLE, false), MODE_IDLE);
    CHECK_EQ(computeMode(false, false, NDP_IDLE, SRP_IDLE, true), MODE_GROUND_SLAP);
    CHECK_EQ(computeMode(false, false, NDP_IDLE, SRP_PREP, true), MODE_SELF_RIGHT_PREP);
    CHECK_EQ(computeMode(false, false, NDP_IDLE, SRP_PUSH, false), MODE_SELF_RIGHT_PUSH);
    CHECK_EQ(computeMode(false, false, NDP_IDLE, SRP_DONE, false), MODE_SELF_RIGHT_PUSH);
    CHECK_EQ(computeMode(false, false, NDP_SELF_RIGHTING, SRP_PREP, false), MODE_ND_SELF_RIGHT);
    CHECK_EQ(computeMode(false, false, NDP_TIPPING, SRP_IDLE, false), MODE_ND_TIPPING);
    CHECK_EQ(computeMode(false, false, NDP_BALANCING, SRP_IDLE, false), MODE_ND_BALANCING);
    CHECK_EQ(computeMode(false, false, NDP_EXITING, SRP_IDLE, false), MODE_ND_EXITING);
    CHECK_EQ(computeMode(false, true, NDP_BALANCING, SRP_IDLE, false), MODE_ESTOP);
    CHECK_EQ(computeMode(true, true, NDP_BALANCING, SRP_IDLE, false), MODE_OTA);
}

TEST(util_plan_telemetry_blob) {
    uint32_t first = 99;
    CHECK_EQ(planTelemetryBlob(0, 0, 0, 0, &first), 0u);
    CHECK_EQ(first, 0u);
    CHECK_EQ(planTelemetryBlob(1, 100, 0, 0, &first), 100u);
    CHECK_EQ(first, 1u);
    CHECK_EQ(planTelemetryBlob(51, 150, 10, 0, &first), 100u);  // since older than ring
    CHECK_EQ(first, 51u);
    CHECK_EQ(planTelemetryBlob(51, 150, 120, 0, &first), 30u);
    CHECK_EQ(first, 121u);
    CHECK_EQ(planTelemetryBlob(51, 150, 120, 10, &first), 10u);
    CHECK_EQ(first, 121u);
    CHECK_EQ(planTelemetryBlob(51, 150, 150, 0, &first), 0u);
    CHECK_EQ(planTelemetryBlob(51, 150, 500, 0, &first), 0u);
}

TEST(util_link_conn_filter_ignores_gamepad_connections) {
    LinkConnFilter f;
    CHECK(!f.connected());
    // Bluepad32 connects a BLE gamepad: robot is the central -> not the link
    CHECK(!f.onConnected(0x0040, false));
    CHECK(!f.connected());
    CHECK(!f.isLink(0x0040));
    // The bridge connects: robot is the peripheral -> link
    CHECK(f.onConnected(0x0041, true));
    CHECK(f.isLink(0x0041));
    uint8_t gen = f.generation();
    // A second peripheral connection cannot replace the link
    CHECK(!f.onConnected(0x0042, true));
    CHECK(f.isLink(0x0041));
    // The gamepad disconnecting does not end the link
    CHECK(!f.onDisconnected(0x0040));
    CHECK(f.isLink(0x0041));
    CHECK(!f.isLink(LinkConnFilter::NONE));
    CHECK(f.onDisconnected(0x0041));
    CHECK(!f.connected());
    CHECK(f.onConnected(0x0043, true));
    CHECK(f.generation() != gen);
}
