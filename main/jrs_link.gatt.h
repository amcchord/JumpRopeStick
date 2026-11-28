
// clang-format off
// main/jrs_link.gatt.h generated from main/jrs_link.gatt for BTstack
// it needs to be regenerated when the .gatt file is updated. 

// To generate main/jrs_link.gatt.h:
// components/btstack/tool/compile_gatt.py main/jrs_link.gatt main/jrs_link.gatt.h

// att db format version 1

// binary attribute representation:
// - size in bytes (16), flags(16), handle (16), uuid (16/128), value(...)

#include <stdint.h>

// Reference: https://en.cppreference.com/w/cpp/feature_test
#if __cplusplus >= 200704L
constexpr
#endif
const uint8_t profile_data[] =
{
    // ATT DB Version
    1,

    // JRS link GATT database (robot = GATT server / BLE peripheral on BTstack).
    // Spec: docs/protocol.md section 2.1. UUIDs: shared/jrs_protocol/include/jrs/protocol.h
    //
    // The generated header main/jrs_link.gatt.h is committed. Regenerate after editing:
    //   ~/.platformio/penv/bin/python components/btstack/tool/compile_gatt.py main/jrs_link.gatt main/jrs_link.gatt.h
    //
    // No GATT_DATABASE_HASH (would need pycryptodome) and no security requirements:
    // the bridge must NOT pair/encrypt (Bluepad32's SM handler disconnects LE peers
    // that complete pairing but are not gamepads).
    // 0x0001 PRIMARY_SERVICE-GAP_SERVICE
    0x0a, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x28, 0x00, 0x18, 
    // Name is "JRS-XXXX" (built at runtime from the BT address) -> served dynamically.
    // 0x0002 CHARACTERISTIC-GAP_DEVICE_NAME - READ | DYNAMIC
    0x0d, 0x00, 0x02, 0x00, 0x02, 0x00, 0x03, 0x28, 0x02, 0x03, 0x00, 0x00, 0x2a, 
    // 0x0003 VALUE CHARACTERISTIC-GAP_DEVICE_NAME - READ | DYNAMIC
    // READ_ANYBODY
    0x08, 0x00, 0x02, 0x01, 0x03, 0x00, 0x00, 0x2a, 
    // JRS link service
    // 0x0004 PRIMARY_SERVICE-4A520001-B1E5-4C0A-9F3E-6D6A72730000
    0x18, 0x00, 0x02, 0x00, 0x04, 0x00, 0x00, 0x28, 0x00, 0x00, 0x73, 0x72, 0x6a, 0x6d, 0x3e, 0x9f, 0x0a, 0x4c, 0xe5, 0xb1, 0x01, 0x00, 0x52, 0x4a, 
    // RX: host -> robot. One message per write.
    // 0x0005 CHARACTERISTIC-4A520002-B1E5-4C0A-9F3E-6D6A72730000 - WRITE | WRITE_WITHOUT_RESPONSE | DYNAMIC
    0x1b, 0x00, 0x02, 0x00, 0x05, 0x00, 0x03, 0x28, 0x0c, 0x06, 0x00, 0x00, 0x00, 0x73, 0x72, 0x6a, 0x6d, 0x3e, 0x9f, 0x0a, 0x4c, 0xe5, 0xb1, 0x02, 0x00, 0x52, 0x4a, 
    // 0x0006 VALUE CHARACTERISTIC-4A520002-B1E5-4C0A-9F3E-6D6A72730000 - WRITE | WRITE_WITHOUT_RESPONSE | DYNAMIC
    // WRITE_ANYBODY
    0x16, 0x00, 0x0c, 0x03, 0x06, 0x00, 0x00, 0x00, 0x73, 0x72, 0x6a, 0x6d, 0x3e, 0x9f, 0x0a, 0x4c, 0xe5, 0xb1, 0x02, 0x00, 0x52, 0x4a, 
    // TX: robot -> host. One message per notification.
    // 0x0007 CHARACTERISTIC-4A520003-B1E5-4C0A-9F3E-6D6A72730000 - NOTIFY | DYNAMIC
    0x1b, 0x00, 0x02, 0x00, 0x07, 0x00, 0x03, 0x28, 0x10, 0x08, 0x00, 0x00, 0x00, 0x73, 0x72, 0x6a, 0x6d, 0x3e, 0x9f, 0x0a, 0x4c, 0xe5, 0xb1, 0x03, 0x00, 0x52, 0x4a, 
    // 0x0008 VALUE CHARACTERISTIC-4A520003-B1E5-4C0A-9F3E-6D6A72730000 - NOTIFY | DYNAMIC
    // 
    0x16, 0x00, 0x00, 0x03, 0x08, 0x00, 0x00, 0x00, 0x73, 0x72, 0x6a, 0x6d, 0x3e, 0x9f, 0x0a, 0x4c, 0xe5, 0xb1, 0x03, 0x00, 0x52, 0x4a, 
    // 0x0009 CLIENT_CHARACTERISTIC_CONFIGURATION
    // READ_ANYBODY, WRITE_ANYBODY
    0x0a, 0x00, 0x0e, 0x01, 0x09, 0x00, 0x02, 0x29, 0x00, 0x00, 
    // END
    0x00, 0x00, 
}; // total size 103 bytes 


//
// list service handle ranges
//
#define ATT_SERVICE_GAP_SERVICE_START_HANDLE 0x0001
#define ATT_SERVICE_GAP_SERVICE_END_HANDLE 0x0003
#define ATT_SERVICE_GAP_SERVICE_01_START_HANDLE 0x0001
#define ATT_SERVICE_GAP_SERVICE_01_END_HANDLE 0x0003
#define ATT_SERVICE_4A520001_B1E5_4C0A_9F3E_6D6A72730000_START_HANDLE 0x0004
#define ATT_SERVICE_4A520001_B1E5_4C0A_9F3E_6D6A72730000_END_HANDLE 0x0009
#define ATT_SERVICE_4A520001_B1E5_4C0A_9F3E_6D6A72730000_01_START_HANDLE 0x0004
#define ATT_SERVICE_4A520001_B1E5_4C0A_9F3E_6D6A72730000_01_END_HANDLE 0x0009

//
// list mapping between characteristics and handles
//
#define ATT_CHARACTERISTIC_GAP_DEVICE_NAME_01_VALUE_HANDLE 0x0003
#define ATT_CHARACTERISTIC_4A520002_B1E5_4C0A_9F3E_6D6A72730000_01_VALUE_HANDLE 0x0006
#define ATT_CHARACTERISTIC_4A520003_B1E5_4C0A_9F3E_6D6A72730000_01_VALUE_HANDLE 0x0008
#define ATT_CHARACTERISTIC_4A520003_B1E5_4C0A_9F3E_6D6A72730000_01_CLIENT_CONFIGURATION_HANDLE 0x0009
