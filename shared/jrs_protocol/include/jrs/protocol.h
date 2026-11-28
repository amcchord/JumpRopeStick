// =============================================================================
// JumpRopeStick Link Protocol v1  (shared by robot, bridge, and host tools)
// =============================================================================
// Header-only, no Arduino/ESP-IDF dependencies. Compiles on the robot
// (ESP-IDF + Arduino component), the M5Stack Core2 bridge (Arduino), and the
// host (native tests).  Human-readable spec: docs/protocol.md
//
// A *message* is:   [MsgHeader (4 bytes)] [payload (0..MAX_PAYLOAD bytes)]
//
// Transports carry whole messages:
//   - BLE:    one message per GATT write (RX char) / notification (TX char).
//   - Serial: host <-> bridge, framed with COBS + CRC-16 (see framing.h).
//   - WiFi:   POST /api/link carries messages, each prefixed with a u16 length.
//
// Message type ranges:
//   0x01..0x3F  host -> robot requests/commands   (bridge forwards over BLE)
//   0x40..0x7F  robot -> host replies/stream      (bridge forwards to serial)
//   0x80..0xBF  host -> bridge local commands     (never forwarded)
//   0xC0..0xFF  bridge -> host local messages     (never forwarded)
//
// All multi-byte fields are little-endian. All payload structs are packed.
// Strings are fixed-size, NUL-padded char arrays unless noted as "tail text"
// (variable length, runs to the end of the message, not NUL-terminated).
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace jrs {

constexpr uint8_t PROTOCOL_VERSION = 1;

// Largest message we ever build. BLE notifications are limited to (ATT MTU - 3);
// the bridge requests MTU 517 so 514 bytes fit. Senders MUST NOT exceed the
// negotiated link MTU; MAX_MESSAGE is the absolute upper bound.
constexpr size_t MAX_MESSAGE = 512;
constexpr size_t HEADER_SIZE = 4;
constexpr size_t MAX_PAYLOAD = MAX_MESSAGE - HEADER_SIZE;

// Minimum ATT MTU the robot needs to stream telemetry (1 sample per TELEM).
// telemetry::SAMPLE_SIZE (130) + 4 header + 4 telem header + 3 ATT = 141.
constexpr uint16_t MIN_LINK_MTU = 160;

// -----------------------------------------------------------------------------
// BLE GATT identifiers (robot = peripheral/GATT server, bridge = central)
// -----------------------------------------------------------------------------
// Service:   4A520001-B1E5-4C0A-9F3E-6D6A72730000
// RX char:   4A520002-B1E5-4C0A-9F3E-6D6A72730000  host->robot  WRITE | WRITE_WITHOUT_RESPONSE
// TX char:   4A520003-B1E5-4C0A-9F3E-6D6A72730000  robot->host  NOTIFY
#define JRS_BLE_SERVICE_UUID "4A520001-B1E5-4C0A-9F3E-6D6A72730000"
#define JRS_BLE_RX_CHAR_UUID "4A520002-B1E5-4C0A-9F3E-6D6A72730000"
#define JRS_BLE_TX_CHAR_UUID "4A520003-B1E5-4C0A-9F3E-6D6A72730000"
// Advertised name prefix. Full name: "JRS-" + last 2 bytes of BT MAC in hex.
#define JRS_BLE_NAME_PREFIX "JRS-"

// 128-bit UUIDs in little-endian byte order (as they appear in advertising data).
inline constexpr uint8_t BLE_SERVICE_UUID_LE[16] = {
    0x00, 0x00, 0x73, 0x72, 0x6A, 0x6D, 0x3E, 0x9F, 0x0A, 0x4C, 0xE5, 0xB1, 0x01, 0x00, 0x52, 0x4A};

// -----------------------------------------------------------------------------
// Header
// -----------------------------------------------------------------------------
enum HeaderFlags : uint8_t {
    HF_REPLY = 0x01,   // Message is a reply to a request; seq echoes the request seq
    HF_REPLAY = 0x02,  // Telemetry from the robot's ring buffer (DUMP), not live
    HF_LAST = 0x04,    // Last message of a multi-message reply (PARAM_LIST, SCHEMA)
};

#pragma pack(push, 1)
struct MsgHeader {
    uint8_t type;   // MsgType
    uint8_t flags;  // HeaderFlags
    uint16_t seq;   // Requests: chosen by sender. Replies: echo request seq.
};
#pragma pack(pop)
static_assert(sizeof(MsgHeader) == HEADER_SIZE, "MsgHeader must be 4 bytes");

enum MsgType : uint8_t {
    // ---- host -> robot ------------------------------------------------------
    MSG_PING = 0x01,           // PingPayload                      -> PONG
    MSG_GET_INFO = 0x02,       // (empty)                          -> INFO
    MSG_HEARTBEAT = 0x03,      // (empty)  refresh control lease   -> (none)
    MSG_STREAM_CONFIG = 0x04,  // StreamConfigPayload              -> ACK
    MSG_GAMEPAD = 0x05,        // GamepadPayload  virtual gamepad  -> (none)  takes lease
    MSG_ACTION = 0x06,         // ActionPayload                    -> ACK
    MSG_ARM_TARGET = 0x07,     // ArmTargetPayload                 -> (none)  takes lease
    MSG_DRIVE = 0x08,          // DrivePayload                     -> (none)  takes lease
    MSG_PARAM_GET = 0x09,      // ParamGetPayload                  -> PARAM_VALUE | ACK(err)
    MSG_PARAM_SET = 0x0A,      // ParamSetPayload                  -> PARAM_VALUE | ACK(err)
    MSG_PARAM_LIST = 0x0B,     // ParamGetPayload (start id)       -> PARAM_VALUE* (last has HF_LAST)
    MSG_PARAM_STORE = 0x0C,    // ParamStorePayload                -> ACK
    MSG_MARK = 0x0D,           // MarkPayload + tail text          -> ACK   (adds EV_MARK event)
    MSG_DUMP = 0x0E,           // DumpPayload                      -> DUMP_DATA* then DUMP_END
    MSG_DUMP_CANCEL = 0x0F,    // (empty)                          -> DUMP_END
    MSG_SCHEMA_GET = 0x10,     // SchemaGetPayload                 -> SCHEMA_CHUNK
    MSG_REBOOT = 0x11,         // RebootPayload                    -> ACK, then reboot
    MSG_EVENTS_GET = 0x12,     // EventsGetPayload                 -> EVENT* (replayed, HF_REPLY) then ACK
    MSG_OTA_BEGIN = 0x18,      // OtaBeginPayload                  -> ACK (value = 0) when ready
    MSG_OTA_DATA = 0x19,       // OtaDataPayload + data            -> OTA_STATUS (every chunk)
    MSG_OTA_END = 0x1A,        // (empty)                          -> ACK, then reboot on success
    MSG_OTA_ABORT = 0x1B,      // (empty)                          -> ACK

    // ---- robot -> host ------------------------------------------------------
    MSG_PONG = 0x41,          // PongPayload
    MSG_INFO = 0x42,          // InfoPayload
    MSG_ACK = 0x43,           // AckPayload
    MSG_TELEM = 0x44,         // TelemHeader + count * telemetry::Sample  (live stream)
    MSG_EVENT = 0x45,         // EventPayload + tail text
    MSG_LOG = 0x46,           // LogPayload + tail text  (one formatted log line)
    MSG_PARAM_VALUE = 0x47,   // ParamValuePayload
    MSG_DUMP_DATA = 0x48,     // TelemHeader + count * telemetry::Sample  (HF_REPLAY)
    MSG_DUMP_END = 0x49,      // DumpEndPayload
    MSG_SCHEMA_CHUNK = 0x4A,  // SchemaChunkHeader + bytes
    MSG_OTA_STATUS = 0x4B,    // OtaStatusPayload
    MSG_STATUS = 0x4C,        // StatusPayload  (1 Hz, unsolicited while connected)

    // ---- host -> bridge (local) ---------------------------------------------
    MSG_BRIDGE_GET_STATUS = 0x80,  // (empty)                     -> BRIDGE_STATUS
    MSG_BRIDGE_CONNECT = 0x81,     // tail text: name filter ("" = first JRS robot) -> BRIDGE_ACK
    MSG_BRIDGE_DISCONNECT = 0x82,  // (empty)                     -> BRIDGE_ACK
    MSG_BRIDGE_SCAN = 0x83,        // (empty)  ~3 s scan          -> BRIDGE_SCAN_RESULT* then BRIDGE_ACK

    // ---- bridge -> host (local) ---------------------------------------------
    MSG_BRIDGE_STATUS = 0xC0,       // BridgeStatusPayload (also sent unsolicited at 1 Hz)
    MSG_BRIDGE_LOG = 0xC1,          // LogPayload + tail text
    MSG_BRIDGE_SCAN_RESULT = 0xC2,  // BridgeScanResultPayload + tail text (name)
    MSG_BRIDGE_ACK = 0xC3,          // AckPayload
};

inline constexpr bool isRobotBound(uint8_t type) { return type >= 0x01 && type <= 0x3F; }
inline constexpr bool isRobotOrigin(uint8_t type) { return type >= 0x40 && type <= 0x7F; }
inline constexpr bool isBridgeCommand(uint8_t type) { return type >= 0x80 && type <= 0xBF; }
inline constexpr bool isBridgeOrigin(uint8_t type) { return type >= 0xC0; }

// ACK / OTA status codes
enum Status : uint8_t {
    ST_OK = 0,
    ST_BAD_LENGTH = 1,
    ST_BAD_ARG = 2,
    ST_BUSY = 3,
    ST_NOT_ALLOWED = 4,  // e.g. OTA while motors active, control while e-stopped
    ST_UNKNOWN_TYPE = 5,
    ST_FAILED = 6,
    ST_NOT_CONNECTED = 7,  // bridge: no robot link
    ST_ESTOPPED = 8,
    ST_UNKNOWN_PARAM = 9,
    ST_TIMEOUT = 10,
};

// ACTION ids
enum Action : uint8_t {
    ACT_NONE = 0,
    ACT_ESTOP = 1,              // Latch e-stop: motors stopped (slack), drive neutral, state machines aborted
    ACT_CLEAR_ESTOP = 2,        // Clear the latch (motors re-init on next command)
    ACT_RELEASE = 3,            // Drop the link control lease immediately
    ACT_BALANCE_START = 4,      // Start nose-down balance (same as X press from idle)
    ACT_BALANCE_STOP = 5,       // Exit balance (same as X press while balancing)
    ACT_SELF_RIGHT = 6,         // Self-righting sequence (same as Select)
    ACT_ARMS_HOME = 7,          // Reset arm state, arms to Front (0, 0)
    ACT_SET_ZERO = 8,           // Set mechanical zero at current position (same as Sys)
    ACT_MOTORS_OFF = 9,         // Stop both arm motors (slack) without latching e-stop
    ACT_BALANCE_ARM_OFFSET = 10,// arg0 = left, arg1 = right offset (rad) added to balance pose
    ACT_WIFI_ENABLE = 11,       // arg0 = 0 -> WiFi off, 1 -> WiFi on (runtime only)
};

// Field type codes (used by telemetry::FieldDesc and ParamValuePayload)
enum FieldType : uint8_t {
    FT_U8 = 1, FT_I8 = 2, FT_U16 = 3, FT_I16 = 4, FT_U32 = 5, FT_I32 = 6, FT_F32 = 7,
};

#pragma pack(push, 1)

// ---- host -> robot payloads -------------------------------------------------
struct PingPayload {
    uint32_t host_ms;  // echoed back in PONG
};

struct StreamConfigPayload {
    uint8_t enable;     // 0 = stop live TELEM, 1 = start
    uint8_t divider;    // stream every Nth 100 Hz sample (1 = 100 Hz, 2 = 50 Hz, ...); 0 -> 2
    uint8_t logs;       // 1 = also forward log lines as MSG_LOG
    uint8_t reserved;
};

struct GamepadPayload {  // Mirrors the robot's ControllerState (Bluepad32 ranges)
    int16_t lx, ly, rx, ry;  // -512..512
    uint16_t l2, r2;         // 0..1023
    uint16_t buttons;        // Bluepad32 button bitmask (A=0x01,B=0x02,X=0x04,Y=0x08,L1=0x10,R1=0x20,L2=0x40,R2=0x80,L3=0x100,R3=0x200)
    uint8_t misc;            // System=0x01, Select=0x02, Start=0x04, Capture=0x08
    uint8_t dpad;            // Up=1, Down=2, Right=4, Left=8
};

struct ActionPayload {
    uint8_t action;  // Action
    uint8_t reserved[3];
    float arg0;
    float arg1;
};

struct ArmTargetPayload {  // Direct arm position command (target space, rad)
    float left;
    float right;
};

struct DrivePayload {  // Direct wheel command, -1..1 (bypasses expo/slow mode, keeps smoothing)
    float left;
    float right;
};

struct ParamGetPayload {
    uint16_t id;  // PARAM_GET: param id. PARAM_LIST: first id to list (0 = all)
};

struct ParamSetPayload {
    uint16_t id;
    uint16_t reserved;
    float value;
};

enum ParamStoreOp : uint8_t {
    PSTORE_SAVE = 0,      // persist all current values to NVS
    PSTORE_LOAD = 1,      // reload values from NVS
    PSTORE_DEFAULTS = 2,  // reset all values to compiled defaults (does not save)
};

struct ParamStorePayload {
    uint8_t op;  // ParamStoreOp
};

struct MarkPayload {
    uint16_t code;  // free-form host code; text follows as tail text (<= 48 bytes kept)
};

struct DumpPayload {
    uint32_t from_seq;   // first sample seq wanted (0 = oldest available)
    uint32_t max_count;  // 0 = everything available
};

struct SchemaGetPayload {
    uint32_t offset;  // byte offset into telemetry::SCHEMA_JSON
};

constexpr uint32_t REBOOT_MAGIC = 0x21544252u;  // "RBT!"
struct RebootPayload {
    uint32_t magic;  // must be REBOOT_MAGIC
};

struct EventsGetPayload {
    uint32_t since_index;  // replay events with index > since_index (0 = all retained)
};

struct OtaBeginPayload {
    uint32_t size;       // image size in bytes
    uint8_t sha256[32];  // SHA-256 of the image; verified before switching boot partition
};

struct OtaDataPayload {
    uint32_t offset;  // byte offset of the data that follows; must equal bytes received so far
};

// ---- robot -> host payloads -------------------------------------------------
struct PongPayload {
    uint32_t host_ms;   // echo of PingPayload::host_ms
    uint32_t robot_ms;  // robot uptime
};

struct InfoPayload {
    uint8_t protocol_version;  // PROTOCOL_VERSION
    uint8_t reserved0;
    uint16_t sample_size;      // telemetry::SAMPLE_SIZE
    uint32_t schema_hash;      // telemetry::SCHEMA_HASH
    uint16_t sample_rate_hz;   // telemetry::SAMPLE_RATE_HZ
    uint16_t param_count;      // number of runtime params
    uint32_t ring_capacity;    // telemetry ring capacity (samples)
    uint32_t ring_oldest_seq;  // oldest sample seq still in the ring
    uint32_t ring_newest_seq;  // newest sample seq
    uint32_t uptime_ms;
    uint16_t link_mtu;         // negotiated ATT MTU (0 on WiFi)
    uint8_t reset_reason;      // esp_reset_reason()
    uint8_t ota_state;         // 0 = normal, 1 = pending verify, 2 = ota in progress
    char fw_version[32];       // esp_app_desc version (git describe)
    char build_date[16];       // "YYYY-MM-DD"
    char name[16];             // BLE name, e.g. "JRS-1A2B"
};

struct AckPayload {
    uint8_t for_type;  // MsgType being acknowledged
    uint8_t status;    // Status
    uint16_t reserved;
    int32_t value;     // command-specific (e.g. bytes accepted, param id)
};

struct TelemHeader {
    uint8_t count;        // number of samples that follow
    uint8_t reserved;
    uint16_t sample_size; // telemetry::SAMPLE_SIZE (lets decoders skip unknown layouts)
};

struct EventPayload {
    uint32_t index;  // monotonic event index since boot
    uint32_t t_ms;
    uint16_t code;   // telemetry::EventCode
    uint16_t reserved;
    float a;
    float b;
    // tail text (optional, <= 48 bytes)
};

enum LogLevel : uint8_t { LL_ERROR = 1, LL_WARN = 2, LL_INFO = 3, LL_DEBUG = 4 };

struct LogPayload {
    uint32_t t_ms;
    uint8_t level;  // LogLevel
    // tail text: "[Tag] message"
};

enum ParamFlags : uint8_t {
    PF_PERSIST = 0x01,   // saved by PARAM_STORE SAVE
    PF_READONLY = 0x02,
    PF_INTEGER = 0x04,   // value is an integer stored as float
};

struct ParamValuePayload {
    uint16_t id;
    uint16_t count;  // total number of params (lets PARAM_LIST callers know when done)
    float value;
    float min;
    float max;
    float def;
    uint8_t flags;   // ParamFlags
    char name[24];   // dotted name, e.g. "nd.kp"
    char unit[8];
};

struct DumpEndPayload {
    uint32_t count;      // samples sent
    uint32_t first_seq;
    uint32_t last_seq;
    uint8_t status;      // ST_OK, or ST_BUSY / ST_FAILED if cancelled
};

struct SchemaChunkHeader {
    uint32_t offset;
    uint32_t total;  // telemetry::SCHEMA_JSON_LEN
    // bytes follow
};

struct OtaStatusPayload {
    uint32_t received;  // total bytes accepted so far
    uint8_t status;     // Status
};

struct StatusPayload {
    uint32_t t_ms;
    uint32_t free_heap;
    uint32_t min_free_heap;
    uint32_t free_psram;
    uint32_t wifi_ip;       // IPv4, network byte order as uint32 (0 = none)
    int8_t wifi_rssi;
    uint8_t wifi_state;     // 0 off, 1 connecting, 2 connected, 3 disconnected
    uint8_t gamepads;       // connected physical gamepads
    uint8_t motors;         // discovered CAN motors
    uint16_t loop_hz;
    uint8_t mode;           // telemetry::Mode
    uint8_t lease;          // 1 if a link client holds the control lease
    uint32_t telem_dropped; // samples dropped from the live stream (TX queue full)
};

// ---- WiFi telemetry download (GET /api/telemetry) ---------------------------
constexpr uint32_t TELEMETRY_BLOB_MAGIC = 0x3154524Au;  // "JRT1" little-endian
struct TelemetryBlobHeader {
    uint32_t magic;        // TELEMETRY_BLOB_MAGIC
    uint32_t schema_hash;  // telemetry::SCHEMA_HASH
    uint16_t sample_size;  // telemetry::SAMPLE_SIZE
    uint16_t reserved;
    uint32_t count;        // samples that follow
    uint32_t oldest_seq;   // oldest seq still in the ring
    uint32_t newest_seq;   // newest seq in the ring
};

// ---- bridge payloads --------------------------------------------------------
enum BridgeLinkState : uint8_t {
    BL_IDLE = 0,
    BL_SCANNING = 1,
    BL_CONNECTING = 2,
    BL_CONNECTED = 3,  // connected + subscribed, ready to forward
};

struct BridgeStatusPayload {
    uint8_t state;      // BridgeLinkState
    int8_t rssi;        // dBm of robot link (0 if unknown)
    uint16_t mtu;       // negotiated ATT MTU
    uint8_t addr[6];    // robot BLE address (LSB first)
    uint8_t protocol_version;
    uint8_t reserved;
    uint32_t uptime_ms;
    uint32_t to_robot;     // messages forwarded host -> robot
    uint32_t from_robot;   // messages forwarded robot -> host
    uint32_t dropped;      // messages dropped (queue full / not connected)
    uint32_t crc_errors;   // serial frames rejected
    char robot_name[16];
};

struct BridgeScanResultPayload {
    uint8_t addr[6];
    int8_t rssi;
    // tail text: advertised name
};

#pragma pack(pop)

// Size checks: these are part of the wire contract. Changing them is a protocol break.
static_assert(sizeof(PingPayload) == 4, "wire size");
static_assert(sizeof(StreamConfigPayload) == 4, "wire size");
static_assert(sizeof(GamepadPayload) == 16, "wire size");
static_assert(sizeof(ActionPayload) == 12, "wire size");
static_assert(sizeof(ArmTargetPayload) == 8, "wire size");
static_assert(sizeof(DrivePayload) == 8, "wire size");
static_assert(sizeof(ParamGetPayload) == 2, "wire size");
static_assert(sizeof(ParamSetPayload) == 8, "wire size");
static_assert(sizeof(ParamStorePayload) == 1, "wire size");
static_assert(sizeof(MarkPayload) == 2, "wire size");
static_assert(sizeof(DumpPayload) == 8, "wire size");
static_assert(sizeof(SchemaGetPayload) == 4, "wire size");
static_assert(sizeof(RebootPayload) == 4, "wire size");
static_assert(sizeof(EventsGetPayload) == 4, "wire size");
static_assert(sizeof(OtaBeginPayload) == 36, "wire size");
static_assert(sizeof(OtaDataPayload) == 4, "wire size");
static_assert(sizeof(PongPayload) == 8, "wire size");
static_assert(sizeof(InfoPayload) == 96, "wire size");
static_assert(sizeof(AckPayload) == 8, "wire size");
static_assert(sizeof(TelemHeader) == 4, "wire size");
static_assert(sizeof(EventPayload) == 20, "wire size");
static_assert(sizeof(LogPayload) == 5, "wire size");
static_assert(sizeof(ParamValuePayload) == 53, "wire size");
static_assert(sizeof(DumpEndPayload) == 13, "wire size");
static_assert(sizeof(SchemaChunkHeader) == 8, "wire size");
static_assert(sizeof(OtaStatusPayload) == 5, "wire size");
static_assert(sizeof(StatusPayload) == 32, "wire size");
static_assert(sizeof(TelemetryBlobHeader) == 24, "wire size");
static_assert(sizeof(BridgeStatusPayload) == 48, "wire size");
static_assert(sizeof(BridgeScanResultPayload) == 7, "wire size");

// Max bytes of OTA data per OTA_DATA message for a given ATT MTU.
// Never exceeds MAX_MESSAGE, even for MTUs above 515 (e.g. 517 -> 504 bytes of data).
constexpr size_t MAX_OTA_CHUNK = MAX_MESSAGE - HEADER_SIZE - sizeof(OtaDataPayload);  // 504
inline constexpr size_t otaChunkForMtu(uint16_t mtu) {
    return (mtu > 3 + HEADER_SIZE + sizeof(OtaDataPayload))
               ? ((size_t)(mtu - 3 - HEADER_SIZE - sizeof(OtaDataPayload)) < MAX_OTA_CHUNK
                      ? (size_t)(mtu - 3 - HEADER_SIZE - sizeof(OtaDataPayload))
                      : MAX_OTA_CHUNK)
               : 0;
}
static_assert(otaChunkForMtu(517) == 504, "OTA chunk must respect MAX_MESSAGE");
static_assert(otaChunkForMtu(247) == 236, "OTA chunk for MTU 247");

// -----------------------------------------------------------------------------
// Tiny message builder / reader helpers (no allocation)
// -----------------------------------------------------------------------------

// Build a message into `out` (capacity `cap`). Returns total length, or 0 if it doesn't fit.
inline size_t buildMessage(uint8_t* out, size_t cap, uint8_t type, uint8_t flags, uint16_t seq,
                           const void* payload, size_t payloadLen,
                           const void* tail = nullptr, size_t tailLen = 0) {
    size_t total = HEADER_SIZE + payloadLen + tailLen;
    if (total > cap || total > MAX_MESSAGE) {
        return 0;
    }
    MsgHeader h;
    h.type = type;
    h.flags = flags;
    h.seq = seq;
    memcpy(out, &h, HEADER_SIZE);
    if (payloadLen) {
        memcpy(out + HEADER_SIZE, payload, payloadLen);
    }
    if (tailLen) {
        memcpy(out + HEADER_SIZE + payloadLen, tail, tailLen);
    }
    return total;
}

// Parse the header of a received message. Returns false if too short.
inline bool parseHeader(const uint8_t* msg, size_t len, MsgHeader& h) {
    if (len < HEADER_SIZE) {
        return false;
    }
    memcpy(&h, msg, HEADER_SIZE);
    return true;
}

// Copy a fixed-size payload struct out of a message (safe for unaligned buffers).
// Returns false if the message payload is shorter than T.
template <typename T>
inline bool readPayload(const uint8_t* msg, size_t len, T& out) {
    if (len < HEADER_SIZE + sizeof(T)) {
        return false;
    }
    memcpy(&out, msg + HEADER_SIZE, sizeof(T));
    return true;
}

// Pointer/length of tail data after a payload struct of size `fixedLen`.
inline const uint8_t* tailData(const uint8_t* msg, size_t len, size_t fixedLen, size_t& tailLen) {
    size_t start = HEADER_SIZE + fixedLen;
    if (len <= start) {
        tailLen = 0;
        return nullptr;
    }
    tailLen = len - start;
    return msg + start;
}

// Copy a C string into a fixed-size NUL-padded field.
inline void copyFixedString(char* dst, size_t dstSize, const char* src) {
    memset(dst, 0, dstSize);
    if (src) {
        size_t n = strlen(src);
        if (n > dstSize) {
            n = dstSize;
        }
        memcpy(dst, src, n);
    }
}

}  // namespace jrs
