// =============================================================================
// TelemetryPeek - extracts a few display values from robot messages
// =============================================================================
// The bridge forwards every robot message unchanged; this only *looks* at
// live TELEM (last sample of each message), STATUS and INFO so the Core2
// screen can show mode / pitch / bus voltage / e-stop / lease without the
// host. DUMP_DATA (replayed history) is ignored. Once an INFO reports a
// schema_hash different from telemetry::SCHEMA_HASH, samples are no longer
// decoded (their layout is unknown); STATUS still is.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"

namespace jrs {
namespace bridge {

// Values older than this are shown as unknown.
constexpr uint32_t PEEK_FRESH_MS = 3000;

struct RobotView {
    // ---- live TELEM (last sample seen) ----
    bool telemValid = false;
    uint32_t telemAtMs = 0;  // bridge time the sample arrived
    uint32_t telemSeq = 0;
    uint32_t telemMsgs = 0;  // TELEM messages parsed
    uint32_t telemRejected = 0;
    uint8_t mode = 0;   // telemetry::Mode
    uint8_t input = 0;  // telemetry::Input
    uint16_t flags = 0; // telemetry::Flag bits
    float pitchRad = 0.0f;
    float vbusV = 0.0f;

    // ---- STATUS (1 Hz) ----
    bool statusValid = false;
    uint32_t statusAtMs = 0;
    StatusPayload status = {};

    // ---- INFO (whenever someone asks) ----
    bool infoValid = false;
    bool schemaMismatch = false;  // INFO.schema_hash != telemetry::SCHEMA_HASH
    uint8_t protocolVersion = 0;
    uint32_t schemaHash = 0;
    char fwVersion[sizeof(InfoPayload::fw_version) + 1] = {};
    char name[sizeof(InfoPayload::name) + 1] = {};
};

class TelemetryPeek {
public:
    // Inspect one robot->host message. Returns true if it updated the view.
    bool onRobotMessage(const uint8_t* msg, size_t len, uint32_t nowMs);

    // Forget everything (e.g. on disconnect).
    void reset() { _v = RobotView(); }

    const RobotView& view() const { return _v; }

    bool telemFresh(uint32_t nowMs) const { return _v.telemValid && (nowMs - _v.telemAtMs) <= PEEK_FRESH_MS; }
    bool statusFresh(uint32_t nowMs) const { return _v.statusValid && (nowMs - _v.statusAtMs) <= PEEK_FRESH_MS; }

    // Robot mode from the freshest of TELEM / STATUS. Returns false if unknown.
    bool mode(uint32_t nowMs, uint8_t& out) const;
    // True if the robot reports e-stop (mode estop or FLAG_ESTOP) in fresh data.
    bool estopActive(uint32_t nowMs) const;
    // True if fresh data says a link client holds the control lease.
    bool leaseHeld(uint32_t nowMs) const;
    // Bridge time of the newest TELEM/STATUS (0 if none).
    uint32_t lastStateAtMs() const;

private:
    void onTelem(const uint8_t* msg, size_t len, uint32_t nowMs);

    RobotView _v;
};

// Schema name for a telemetry::Mode value ("idle", "nd_balancing", ...);
// "unknown" for values not in the schema.
const char* modeName(uint8_t mode);

}  // namespace bridge
}  // namespace jrs
