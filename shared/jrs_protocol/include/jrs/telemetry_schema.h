// GENERATED FILE - DO NOT EDIT.
// Source: shared/telemetry_schema.json
// Regenerate: python3 tools/codegen/gen_telemetry_schema.py
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace jrs {
namespace telemetry {

constexpr uint32_t SCHEMA_VERSION = 1;
constexpr uint32_t SCHEMA_HASH = 0x6B2C7583u;  // FNV-1a 32 of canonical schema JSON
constexpr uint32_t SAMPLE_RATE_HZ = 100;
constexpr size_t SAMPLE_SIZE = 130;
constexpr size_t FIELD_COUNT = 43;

#pragma pack(push, 1)
struct Sample {
    uint32_t  seq;  // Monotonic sample sequence number since boot (gaps = dropped samples)
    uint32_t  t_ms;  // Robot uptime when the sample was taken [ms]
    uint32_t  loop_max_us;  // Longest main-loop iteration since the previous sample [us]
    uint16_t  ctrl_dt_us;  // Time since the previous control tick (nominal 10000) [us]
    uint16_t  flags;  // Status bitfield, see flags
    uint8_t   mode;  // High-level robot mode / state-machine state
    uint8_t   input;  // Active command source
    uint8_t   arm_l_fault;  // Left arm motor fault bits (RobStride feedback)
    uint8_t   arm_r_fault;  // Right arm motor fault bits (RobStride feedback)
    float     pitch_rad;  // Pitch estimate. 0 = level, -pi/2 = nose down, +pi/2 = nose up [rad]
    float     pitch_rate_rad_s;  // Pitch rate from gyro (gyro_z converted to rad/s) [rad/s]
    float     accel_x_g;  // Raw accel X (sensor frame; vertical when level, +1 g upright) [g]
    float     accel_y_g;  // Raw accel Y (sensor frame; forward axis, +1 g nose down) [g]
    float     accel_z_g;  // Raw accel Z (sensor frame; lateral/roll axis) [g]
    float     gyro_x_dps;  // Raw gyro X (sensor frame) [deg/s]
    float     gyro_y_dps;  // Raw gyro Y (sensor frame) [deg/s]
    float     gyro_z_dps;  // Raw gyro Z (sensor frame; pitch axis) [deg/s]
    float     bal_err_rad;  // Balance controller error (setpoint - pitch); 0 when not balancing [rad]
    float     bal_out_rad;  // Balance PID output after clamping; 0 when not balancing [rad]
    float     bal_i;  // Balance PID integral state [rad*s]
    float     bal_ramp;  // Balance pose ramp progress 0..1 (tip pose -> balance pose)
    float     arm_l_tgt_rad;  // Left arm commanded position (target space) [rad]
    float     arm_r_tgt_rad;  // Right arm commanded position (target space) [rad]
    float     arm_l_pos_rad;  // Left arm measured position (target space) [rad]
    float     arm_r_pos_rad;  // Right arm measured position (target space) [rad]
    float     arm_l_vel_rad_s;  // Left arm measured velocity (target space) [rad/s]
    float     arm_r_vel_rad_s;  // Right arm measured velocity (target space) [rad/s]
    float     arm_l_tau_nm;  // Left arm measured torque (target space) [N*m]
    float     arm_r_tau_nm;  // Right arm measured torque (target space) [N*m]
    float     drive_l;  // Left wheel command after smoothing, -1..1
    float     drive_r;  // Right wheel command after smoothing, -1..1
    float     vbus_v;  // Motor bus voltage (slowly polled; 0 if unknown) [V]
    int16_t   stick_lx;  // Active input left stick X, -512..512
    int16_t   stick_ly;  // Active input left stick Y, -512..512
    int16_t   stick_rx;  // Active input right stick X, -512..512
    int16_t   stick_ry;  // Active input right stick Y, -512..512
    uint16_t  trig_l2;  // Active input L2 trigger, 0..1023
    uint16_t  trig_r2;  // Active input R2 trigger, 0..1023
    uint16_t  buttons;  // Active input button bitmask (Bluepad32 layout)
    uint8_t   misc_buttons;  // Active input misc buttons (System=0x01, Select=0x02, Start=0x04)
    uint8_t   dpad;  // Active input d-pad (Up=1, Down=2, Right=4, Left=8)
    int8_t    arm_l_temp_c;  // Left arm motor temperature [degC]
    int8_t    arm_r_temp_c;  // Right arm motor temperature [degC]
};
#pragma pack(pop)
static_assert(sizeof(Sample) == SAMPLE_SIZE, "telemetry Sample size mismatch");

enum Mode : uint8_t {
    MODE_IDLE = 0,
    MODE_SELF_RIGHT_PREP = 10,
    MODE_SELF_RIGHT_PUSH = 11,
    MODE_ND_SELF_RIGHT = 20,
    MODE_ND_TIPPING = 21,
    MODE_ND_BALANCING = 22,
    MODE_ND_EXITING = 23,
    MODE_GROUND_SLAP = 30,
    MODE_ESTOP = 90,
    MODE_OTA = 91,
};

enum Input : uint8_t {
    INPUT_NONE = 0,
    INPUT_GAMEPAD = 1,
    INPUT_LINK = 2,
};

// Bit masks for Sample::flags
enum Flag : uint16_t {
    FLAG_UPSIDE_DOWN = (1u << 0),
    FLAG_GAMEPAD_CONNECTED = (1u << 1),
    FLAG_LINK_CONNECTED = (1u << 2),
    FLAG_LINK_CONTROL = (1u << 3),
    FLAG_ESTOP = (1u << 4),
    FLAG_ARM_L_STALE = (1u << 5),
    FLAG_ARM_R_STALE = (1u << 6),
    FLAG_ARM_L_ENABLED = (1u << 7),
    FLAG_ARM_R_ENABLED = (1u << 8),
    FLAG_WIFI_CONNECTED = (1u << 9),
    FLAG_CAN_OK = (1u << 10),
    FLAG_OTA_ACTIVE = (1u << 11),
    FLAG_DRIVE_OVERRIDE = (1u << 12),
};

// Event codes (EVENT message / JSONL type=event)
enum EventCode : uint16_t {
    EV_BOOT = 1,  // Firmware started
    EV_MODE_CHANGE = 2,  // Robot mode changed (values are mode enum)
    EV_ESTOP = 3,  // Emergency stop latched (source: 0=link,1=bridge screen,2=gamepad,3=internal)
    EV_ESTOP_CLEAR = 4,  // Emergency stop cleared
    EV_LINK_CONNECT = 5,  // BLE link client connected
    EV_LINK_DISCONNECT = 6,  // BLE link client disconnected
    EV_LEASE_TIMEOUT = 7,  // Link control lease expired; link commands released
    EV_GAMEPAD_CONNECT = 8,  // Physical gamepad connected
    EV_GAMEPAD_DISCONNECT = 9,  // Physical gamepad disconnected
    EV_PARAM_SET = 10,  // Runtime parameter changed (text = name)
    EV_MARK = 11,  // Host annotation (text = label)
    EV_MOTOR_FAULT = 12,  // Arm motor reported a fault
    EV_BALANCE_ENGAGED = 13,  // Nose-down PID engaged
    EV_BALANCE_LOST = 14,  // Lost balance, re-entering tipping
    EV_TIP_TIMEOUT = 15,  // Tipping did not reach balance in time
    EV_ACTION = 16,  // Link ACTION executed
    EV_OTA_BEGIN = 17,  // OTA update started (source: 0=wifi, 1=link)
    EV_OTA_END = 18,  // OTA update finished (status 0 = ok)
    EV_WIFI_CONNECT = 19,  // WiFi connected
    EV_WIFI_DISCONNECT = 20,  // WiFi disconnected
    EV_MOTOR_INIT = 21,  // Arm motor (re)initialised for position control
};

// Field descriptor table (type codes match jrs::FieldType in protocol.h)
struct FieldDesc {
    const char* name;
    uint8_t type;
    uint16_t offset;
    const char* unit;
};

inline constexpr FieldDesc FIELDS[FIELD_COUNT] = {
    {"seq", 5, offsetof(Sample, seq), ""},
    {"t_ms", 5, offsetof(Sample, t_ms), "ms"},
    {"loop_max_us", 5, offsetof(Sample, loop_max_us), "us"},
    {"ctrl_dt_us", 3, offsetof(Sample, ctrl_dt_us), "us"},
    {"flags", 3, offsetof(Sample, flags), ""},
    {"mode", 1, offsetof(Sample, mode), ""},
    {"input", 1, offsetof(Sample, input), ""},
    {"arm_l_fault", 1, offsetof(Sample, arm_l_fault), ""},
    {"arm_r_fault", 1, offsetof(Sample, arm_r_fault), ""},
    {"pitch_rad", 7, offsetof(Sample, pitch_rad), "rad"},
    {"pitch_rate_rad_s", 7, offsetof(Sample, pitch_rate_rad_s), "rad/s"},
    {"accel_x_g", 7, offsetof(Sample, accel_x_g), "g"},
    {"accel_y_g", 7, offsetof(Sample, accel_y_g), "g"},
    {"accel_z_g", 7, offsetof(Sample, accel_z_g), "g"},
    {"gyro_x_dps", 7, offsetof(Sample, gyro_x_dps), "deg/s"},
    {"gyro_y_dps", 7, offsetof(Sample, gyro_y_dps), "deg/s"},
    {"gyro_z_dps", 7, offsetof(Sample, gyro_z_dps), "deg/s"},
    {"bal_err_rad", 7, offsetof(Sample, bal_err_rad), "rad"},
    {"bal_out_rad", 7, offsetof(Sample, bal_out_rad), "rad"},
    {"bal_i", 7, offsetof(Sample, bal_i), "rad*s"},
    {"bal_ramp", 7, offsetof(Sample, bal_ramp), ""},
    {"arm_l_tgt_rad", 7, offsetof(Sample, arm_l_tgt_rad), "rad"},
    {"arm_r_tgt_rad", 7, offsetof(Sample, arm_r_tgt_rad), "rad"},
    {"arm_l_pos_rad", 7, offsetof(Sample, arm_l_pos_rad), "rad"},
    {"arm_r_pos_rad", 7, offsetof(Sample, arm_r_pos_rad), "rad"},
    {"arm_l_vel_rad_s", 7, offsetof(Sample, arm_l_vel_rad_s), "rad/s"},
    {"arm_r_vel_rad_s", 7, offsetof(Sample, arm_r_vel_rad_s), "rad/s"},
    {"arm_l_tau_nm", 7, offsetof(Sample, arm_l_tau_nm), "N*m"},
    {"arm_r_tau_nm", 7, offsetof(Sample, arm_r_tau_nm), "N*m"},
    {"drive_l", 7, offsetof(Sample, drive_l), ""},
    {"drive_r", 7, offsetof(Sample, drive_r), ""},
    {"vbus_v", 7, offsetof(Sample, vbus_v), "V"},
    {"stick_lx", 4, offsetof(Sample, stick_lx), ""},
    {"stick_ly", 4, offsetof(Sample, stick_ly), ""},
    {"stick_rx", 4, offsetof(Sample, stick_rx), ""},
    {"stick_ry", 4, offsetof(Sample, stick_ry), ""},
    {"trig_l2", 3, offsetof(Sample, trig_l2), ""},
    {"trig_r2", 3, offsetof(Sample, trig_r2), ""},
    {"buttons", 3, offsetof(Sample, buttons), ""},
    {"misc_buttons", 1, offsetof(Sample, misc_buttons), ""},
    {"dpad", 1, offsetof(Sample, dpad), ""},
    {"arm_l_temp_c", 2, offsetof(Sample, arm_l_temp_c), "degC"},
    {"arm_r_temp_c", 2, offsetof(Sample, arm_r_temp_c), "degC"},
};

// Canonical (compact, key-sorted) schema JSON; served over WiFi and the link.
inline constexpr char SCHEMA_JSON[] =
    "{\"byte_order\":\"little\",\"description\":\"JumpRopeStick robot telemetry sample. One sample is recorded p"
    "er control tick (100 Hz). This file is the single source of truth: shared/jrs_protocol/include/jrs/t"
    "elemetry_schema.h is generated from it (tools/codegen/gen_telemetry_schema.py) and the Python host t"
    "ools read it directly. Field names carry their unit as a suffix. Arm values are in 'target space' (r"
    "ight arm sign-flipped so both arms read the same for a symmetric pose). Pitch: 0 = level, negative ="
    " nose down, -pi/2 = nose straight down.\",\"enums\":{\"input\":{\"0\":\"none\",\"1\":\"gamepad\",\"2\":\"link\"},\"mod"
    "e\":{\"0\":\"idle\",\"10\":\"self_right_prep\",\"11\":\"self_right_push\",\"20\":\"nd_self_right\",\"21\":\"nd_tipping\","
    "\"22\":\"nd_balancing\",\"23\":\"nd_exiting\",\"30\":\"ground_slap\",\"90\":\"estop\",\"91\":\"ota\"}},\"events\":{\"1\":{\"a"
    "\":\"reset_reason\",\"b\":\"\",\"desc\":\"Firmware started\",\"name\":\"boot\"},\"10\":{\"a\":\"param_id\",\"b\":\"value\",\"d"
    "esc\":\"Runtime parameter changed (text = name)\",\"name\":\"param_set\"},\"11\":{\"a\":\"code\",\"b\":\"\",\"desc\":\"H"
    "ost annotation (text = label)\",\"name\":\"mark\"},\"12\":{\"a\":\"can_id\",\"b\":\"fault_bits\",\"desc\":\"Arm motor "
    "reported a fault\",\"name\":\"motor_fault\"},\"13\":{\"a\":\"pitch_rad\",\"b\":\"\",\"desc\":\"Nose-down PID engaged\","
    "\"name\":\"balance_engaged\"},\"14\":{\"a\":\"pitch_rad\",\"b\":\"\",\"desc\":\"Lost balance, re-entering tipping\",\"n"
    "ame\":\"balance_lost\"},\"15\":{\"a\":\"pitch_rad\",\"b\":\"\",\"desc\":\"Tipping did not reach balance in time\",\"na"
    "me\":\"tip_timeout\"},\"16\":{\"a\":\"action_id\",\"b\":\"arg0\",\"desc\":\"Link ACTION executed\",\"name\":\"action\"},\""
    "17\":{\"a\":\"size_bytes\",\"b\":\"source\",\"desc\":\"OTA update started (source: 0=wifi, 1=link)\",\"name\":\"ota_"
    "begin\"},\"18\":{\"a\":\"status\",\"b\":\"\",\"desc\":\"OTA update finished (status 0 = ok)\",\"name\":\"ota_end\"},\"19"
    "\":{\"a\":\"rssi\",\"b\":\"\",\"desc\":\"WiFi connected\",\"name\":\"wifi_connect\"},\"2\":{\"a\":\"old_mode\",\"b\":\"new_mod"
    "e\",\"desc\":\"Robot mode changed (values are mode enum)\",\"name\":\"mode_change\"},\"20\":{\"a\":\"\",\"b\":\"\",\"des"
    "c\":\"WiFi disconnected\",\"name\":\"wifi_disconnect\"},\"21\":{\"a\":\"can_id\",\"b\":\"zeroed\",\"desc\":\"Arm motor ("
    "re)initialised for position control\",\"name\":\"motor_init\"},\"3\":{\"a\":\"source\",\"b\":\"\",\"desc\":\"Emergency"
    " stop latched (source: 0=link,1=bridge screen,2=gamepad,3=internal)\",\"name\":\"estop\"},\"4\":{\"a\":\"\",\"b\""
    ":\"\",\"desc\":\"Emergency stop cleared\",\"name\":\"estop_clear\"},\"5\":{\"a\":\"mtu\",\"b\":\"\",\"desc\":\"BLE link cli"
    "ent connected\",\"name\":\"link_connect\"},\"6\":{\"a\":\"\",\"b\":\"\",\"desc\":\"BLE link client disconnected\",\"name"
    "\":\"link_disconnect\"},\"7\":{\"a\":\"age_ms\",\"b\":\"\",\"desc\":\"Link control lease expired; link commands rele"
    "ased\",\"name\":\"lease_timeout\"},\"8\":{\"a\":\"slot\",\"b\":\"\",\"desc\":\"Physical gamepad connected\",\"name\":\"gam"
    "epad_connect\"},\"9\":{\"a\":\"slot\",\"b\":\"\",\"desc\":\"Physical gamepad disconnected\",\"name\":\"gamepad_disconn"
    "ect\"}},\"fields\":[{\"desc\":\"Monotonic sample sequence number since boot (gaps = dropped samples)\",\"nam"
    "e\":\"seq\",\"type\":\"u32\",\"unit\":\"\"},{\"desc\":\"Robot uptime when the sample was taken\",\"name\":\"t_ms\",\"typ"
    "e\":\"u32\",\"unit\":\"ms\"},{\"desc\":\"Longest main-loop iteration since the previous sample\",\"name\":\"loop_m"
    "ax_us\",\"type\":\"u32\",\"unit\":\"us\"},{\"desc\":\"Time since the previous control tick (nominal 10000)\",\"nam"
    "e\":\"ctrl_dt_us\",\"type\":\"u16\",\"unit\":\"us\"},{\"desc\":\"Status bitfield, see flags\",\"enum\":\"flags\",\"name\""
    ":\"flags\",\"type\":\"u16\",\"unit\":\"\"},{\"desc\":\"High-level robot mode / state-machine state\",\"enum\":\"mode\""
    ",\"name\":\"mode\",\"type\":\"u8\",\"unit\":\"\"},{\"desc\":\"Active command source\",\"enum\":\"input\",\"name\":\"input\","
    "\"type\":\"u8\",\"unit\":\"\"},{\"desc\":\"Left arm motor fault bits (RobStride feedback)\",\"name\":\"arm_l_fault\""
    ",\"type\":\"u8\",\"unit\":\"\"},{\"desc\":\"Right arm motor fault bits (RobStride feedback)\",\"name\":\"arm_r_faul"
    "t\",\"type\":\"u8\",\"unit\":\"\"},{\"desc\":\"Pitch estimate. 0 = level, -pi/2 = nose down, +pi/2 = nose up\",\"n"
    "ame\":\"pitch_rad\",\"type\":\"f32\",\"unit\":\"rad\"},{\"desc\":\"Pitch rate from gyro (gyro_z converted to rad/s"
    ")\",\"name\":\"pitch_rate_rad_s\",\"type\":\"f32\",\"unit\":\"rad/s\"},{\"desc\":\"Raw accel X (sensor frame; vertic"
    "al when level, +1 g upright)\",\"name\":\"accel_x_g\",\"type\":\"f32\",\"unit\":\"g\"},{\"desc\":\"Raw accel Y (sens"
    "or frame; forward axis, +1 g nose down)\",\"name\":\"accel_y_g\",\"type\":\"f32\",\"unit\":\"g\"},{\"desc\":\"Raw ac"
    "cel Z (sensor frame; lateral/roll axis)\",\"name\":\"accel_z_g\",\"type\":\"f32\",\"unit\":\"g\"},{\"desc\":\"Raw gy"
    "ro X (sensor frame)\",\"name\":\"gyro_x_dps\",\"type\":\"f32\",\"unit\":\"deg/s\"},{\"desc\":\"Raw gyro Y (sensor fr"
    "ame)\",\"name\":\"gyro_y_dps\",\"type\":\"f32\",\"unit\":\"deg/s\"},{\"desc\":\"Raw gyro Z (sensor frame; pitch axis"
    ")\",\"name\":\"gyro_z_dps\",\"type\":\"f32\",\"unit\":\"deg/s\"},{\"desc\":\"Balance controller error (setpoint - pi"
    "tch); 0 when not balancing\",\"name\":\"bal_err_rad\",\"type\":\"f32\",\"unit\":\"rad\"},{\"desc\":\"Balance PID out"
    "put after clamping; 0 when not balancing\",\"name\":\"bal_out_rad\",\"type\":\"f32\",\"unit\":\"rad\"},{\"desc\":\"B"
    "alance PID integral state\",\"name\":\"bal_i\",\"type\":\"f32\",\"unit\":\"rad*s\"},{\"desc\":\"Balance pose ramp pr"
    "ogress 0..1 (tip pose -> balance pose)\",\"name\":\"bal_ramp\",\"type\":\"f32\",\"unit\":\"\"},{\"desc\":\"Left arm "
    "commanded position (target space)\",\"name\":\"arm_l_tgt_rad\",\"type\":\"f32\",\"unit\":\"rad\"},{\"desc\":\"Right "
    "arm commanded position (target space)\",\"name\":\"arm_r_tgt_rad\",\"type\":\"f32\",\"unit\":\"rad\"},{\"desc\":\"Le"
    "ft arm measured position (target space)\",\"name\":\"arm_l_pos_rad\",\"type\":\"f32\",\"unit\":\"rad\"},{\"desc\":\""
    "Right arm measured position (target space)\",\"name\":\"arm_r_pos_rad\",\"type\":\"f32\",\"unit\":\"rad\"},{\"desc"
    "\":\"Left arm measured velocity (target space)\",\"name\":\"arm_l_vel_rad_s\",\"type\":\"f32\",\"unit\":\"rad/s\"},"
    "{\"desc\":\"Right arm measured velocity (target space)\",\"name\":\"arm_r_vel_rad_s\",\"type\":\"f32\",\"unit\":\"r"
    "ad/s\"},{\"desc\":\"Left arm measured torque (target space)\",\"name\":\"arm_l_tau_nm\",\"type\":\"f32\",\"unit\":\""
    "N*m\"},{\"desc\":\"Right arm measured torque (target space)\",\"name\":\"arm_r_tau_nm\",\"type\":\"f32\",\"unit\":\""
    "N*m\"},{\"desc\":\"Left wheel command after smoothing, -1..1\",\"name\":\"drive_l\",\"type\":\"f32\",\"unit\":\"\"},{"
    "\"desc\":\"Right wheel command after smoothing, -1..1\",\"name\":\"drive_r\",\"type\":\"f32\",\"unit\":\"\"},{\"desc\""
    ":\"Motor bus voltage (slowly polled; 0 if unknown)\",\"name\":\"vbus_v\",\"type\":\"f32\",\"unit\":\"V\"},{\"desc\":"
    "\"Active input left stick X, -512..512\",\"name\":\"stick_lx\",\"type\":\"i16\",\"unit\":\"\"},{\"desc\":\"Active inp"
    "ut left stick Y, -512..512\",\"name\":\"stick_ly\",\"type\":\"i16\",\"unit\":\"\"},{\"desc\":\"Active input right st"
    "ick X, -512..512\",\"name\":\"stick_rx\",\"type\":\"i16\",\"unit\":\"\"},{\"desc\":\"Active input right stick Y, -51"
    "2..512\",\"name\":\"stick_ry\",\"type\":\"i16\",\"unit\":\"\"},{\"desc\":\"Active input L2 trigger, 0..1023\",\"name\":"
    "\"trig_l2\",\"type\":\"u16\",\"unit\":\"\"},{\"desc\":\"Active input R2 trigger, 0..1023\",\"name\":\"trig_r2\",\"type\""
    ":\"u16\",\"unit\":\"\"},{\"desc\":\"Active input button bitmask (Bluepad32 layout)\",\"name\":\"buttons\",\"type\":\""
    "u16\",\"unit\":\"\"},{\"desc\":\"Active input misc buttons (System=0x01, Select=0x02, Start=0x04)\",\"name\":\"m"
    "isc_buttons\",\"type\":\"u8\",\"unit\":\"\"},{\"desc\":\"Active input d-pad (Up=1, Down=2, Right=4, Left=8)\",\"na"
    "me\":\"dpad\",\"type\":\"u8\",\"unit\":\"\"},{\"desc\":\"Left arm motor temperature\",\"name\":\"arm_l_temp_c\",\"type\":"
    "\"i8\",\"unit\":\"degC\"},{\"desc\":\"Right arm motor temperature\",\"name\":\"arm_r_temp_c\",\"type\":\"i8\",\"unit\":\""
    "degC\"}],\"flags\":{\"0\":\"upside_down\",\"1\":\"gamepad_connected\",\"10\":\"can_ok\",\"11\":\"ota_active\",\"12\":\"dri"
    "ve_override\",\"2\":\"link_connected\",\"3\":\"link_control\",\"4\":\"estop\",\"5\":\"arm_l_stale\",\"6\":\"arm_r_stale\""
    ",\"7\":\"arm_l_enabled\",\"8\":\"arm_r_enabled\",\"9\":\"wifi_connected\"},\"format\":\"jrs-telemetry\",\"sample_rate"
    "_hz\":100,\"schema_version\":1}";
constexpr size_t SCHEMA_JSON_LEN = 7328;

}  // namespace telemetry
}  // namespace jrs
