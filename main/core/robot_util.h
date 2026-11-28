// =============================================================================
// Small portable helpers for the robot (jrs::robot)
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace jrs {
namespace robot {

// "Nov 28 2026" (__DATE__ / esp_app_desc_t::date) -> "2026-11-28".
// Unparsable input is copied through unchanged (truncated to cap).
void formatBuildDate(const char* cDate, char* out, size_t cap);

// BLE name "JRS-XXXX" from the last two bytes of a BD address given in
// display order (addr[0] is the first byte of "AA:BB:CC:DD:EE:FF").
void bleNameFromAddr(const uint8_t addr[6], char* out, size_t cap);

// State-machine states as small integers (mirrors sketch enums).
enum SelfRightPhase : uint8_t { SRP_IDLE = 0, SRP_PREP = 1, SRP_PUSH = 2, SRP_DONE = 3 };
enum NoseDownPhase : uint8_t { NDP_IDLE = 0, NDP_SELF_RIGHTING = 1, NDP_TIPPING = 2, NDP_BALANCING = 3, NDP_EXITING = 4 };

// High-level telemetry::Mode for the current robot state.
// Priority: OTA > e-stop > nose-down > self-right > ground slap > idle.
uint8_t computeMode(bool otaActive, bool estopped, uint8_t noseDownPhase, uint8_t selfRightPhase, bool groundSlap);

// Plan a GET /api/telemetry?since=&max= download: samples with seq > since,
// at most `max` (0 = all). Returns the count and sets *first (0 if none).
uint32_t planTelemetryBlob(uint32_t oldest, uint32_t newest, uint32_t since, uint32_t max, uint32_t* first);

}  // namespace robot
}  // namespace jrs
