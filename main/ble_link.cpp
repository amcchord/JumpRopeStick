// =============================================================================
// BLE Link - Implementation (BTstack att_server + GAP advertising)
// =============================================================================
// Coexistence with Bluepad32 (verified against components/bluepad32/bt/):
//   * Bluepad32 never calls att_server_init() while its BLE service is
//     disabled (uni_bt_service.c), so this module owns the ATT server and
//     its packet handler.
//   * uni_bt_le.c: LE connection complete for an unknown peer only logs
//     "Device not found" (no disconnect, no pairing request, scanning state
//     untouched); disconnection of an unknown handle is ignored (uni_bt.c).
//   * Bluepad32 sets SM_AUTHREQ_BONDING globally and disconnects LE peers
//     that complete pairing but are not gamepads (SM_EVENT_PAIRING_COMPLETE).
//     The JRS characteristics need no security and the robot never requests
//     it (sm_set_request_security is not enabled), so the bridge must not
//     pair; it does not need to.
//   * BTstack allows one LE peripheral connection by default and pauses /
//     resumes advertising around it (hci.c le_max_number_peripheral_connections).
//   * att_server emits ATT_EVENT_CONNECTED for EVERY LE connection, including
//     Bluepad32's central-role connections to BLE gamepads (att_server.c,
//     GAP_SUBEVENT_LE_CONNECTION_COMPLETE). Only a connection where the robot
//     is the peripheral (gap_get_role == HCI_ROLE_SLAVE) becomes the link
//     (LinkConnFilter); writes, MTU and disconnect events of other
//     connections are ignored.
//   * HCI_ACL_PAYLOAD_SIZE (1695) allows the bridge's ATT MTU 517.
// =============================================================================

#include "ble_link.h"
#include "debug_log.h"
#include "robot_platform.h"

#include "jrs/protocol.h"
#include "robot_msg_queue.h"
#include "robot_util.h"

#include <Bluepad32.h>
#include <btstack.h>

#include "jrs_link.gatt.h"

using namespace jrs;
using namespace jrs::robot;

static const char* TAG = "BLE";

static const uint16_t RX_VALUE_HANDLE = ATT_CHARACTERISTIC_4A520002_B1E5_4C0A_9F3E_6D6A72730000_01_VALUE_HANDLE;
static const uint16_t TX_VALUE_HANDLE = ATT_CHARACTERISTIC_4A520003_B1E5_4C0A_9F3E_6D6A72730000_01_VALUE_HANDLE;
static const uint16_t TX_CCCD_HANDLE =
    ATT_CHARACTERISTIC_4A520003_B1E5_4C0A_9F3E_6D6A72730000_01_CLIENT_CONFIGURATION_HANDLE;
static const uint16_t NAME_HANDLE = ATT_CHARACTERISTIC_GAP_DEVICE_NAME_01_VALUE_HANDLE;

// A write/notification carries up to ATT MTU - 3 bytes: 514 at MTU 517.
// RX slots carry one extra leading byte: the connection generation.
static const uint16_t LINK_SLOT_SIZE = 514;
static const uint16_t RX_SLOT_SIZE = LINK_SLOT_SIZE + 1;
static const uint16_t RX_SLOTS = 16;
static const uint16_t TX_SLOTS = 32;
static const uint16_t RX_SLOTS_FALLBACK = 4;
static const uint16_t TX_SLOTS_FALLBACK = 6;
static const uint16_t ADV_INTERVAL = 0x00A0;  // 100 ms (0.625 ms units)

static MsgQueue s_rx;  // producer: BTstack thread, consumer: CPU1
static MsgQueue s_tx;  // producer: CPU1, consumer: BTstack thread

static char s_name[16] = "JRS-????";
static uint8_t s_advData[3 + 18];
static uint8_t s_scanResp[2 + sizeof(s_name)];
static uint8_t s_scanRespLen = 0;

static volatile bool s_started = false;
static LinkConnFilter s_conn;  // the link connection (robot = peripheral)
static volatile bool s_notify = false;
static volatile uint16_t s_mtu = ATT_DEFAULT_MTU;
static volatile uint32_t s_connectCount = 0;
static volatile uint32_t s_disconnectCount = 0;

static btstack_context_callback_registration_t s_initReg;
static btstack_context_callback_registration_t s_kickReg;

// ---------------------------------------------------------------------------
// BTstack thread
// ---------------------------------------------------------------------------

static void sendNextNotification() {
    hci_con_handle_t con = s_conn.handle();
    if (con == HCI_CON_HANDLE_INVALID || !s_notify) {
        return;
    }
    size_t len = 0;
    const uint8_t* msg = s_tx.front(&len);
    if (msg == nullptr) {
        return;
    }
    uint16_t mtu = att_server_get_mtu(con);
    if (len + 3 > mtu) {
        s_tx.popFront();  // built for a larger MTU than negotiated: drop
        s_tx.countDrop();
    } else {
        uint8_t status = att_server_notify(con, TX_VALUE_HANDLE, msg, (uint16_t)len);
        if (status == BTSTACK_ACL_BUFFERS_FULL) {
            att_server_request_can_send_now_event(con);  // retry the same message
            return;
        }
        s_tx.popFront();
        if (status != ERROR_CODE_SUCCESS) {
            s_tx.countDrop();
        }
    }
    if (s_tx.used() > 0) {
        att_server_request_can_send_now_event(con);
    }
}

static void attPacketHandler(uint8_t packetType, uint16_t channel, uint8_t* packet, uint16_t size) {
    (void)channel;
    (void)size;
    if (packetType != HCI_EVENT_PACKET) {
        return;
    }
    switch (hci_event_packet_get_type(packet)) {
        case ATT_EVENT_CONNECTED: {
            hci_con_handle_t con = att_event_connected_get_handle(packet);
            if (s_conn.connected()) {
                break;  // a link client exists (only one peripheral connection anyway)
            }
            if (!s_conn.onConnected(con, gap_get_role(con) == HCI_ROLE_SLAVE)) {
                break;  // Bluepad32 gamepad connection (robot = central): not the link
            }
            s_tx.clear();  // stale output from a previous client
            s_notify = false;
            s_mtu = att_server_get_mtu(con);
            s_connectCount = s_connectCount + 1;
            break;
        }
        case ATT_EVENT_MTU_EXCHANGE_COMPLETE:
            if (s_conn.isLink(att_event_mtu_exchange_complete_get_handle(packet))) {
                s_mtu = att_event_mtu_exchange_complete_get_MTU(packet);
            }
            break;
        case ATT_EVENT_CAN_SEND_NOW:
            sendNextNotification();  // only ever requested for the link connection
            break;
        case ATT_EVENT_DISCONNECTED:
            if (s_conn.onDisconnected(att_event_disconnected_get_handle(packet))) {
                s_notify = false;
                s_mtu = ATT_DEFAULT_MTU;
                s_tx.clear();
                s_disconnectCount = s_disconnectCount + 1;
            }
            break;
        default:
            break;
    }
}

static uint16_t attRead(hci_con_handle_t con, uint16_t handle, uint16_t offset, uint8_t* buffer, uint16_t bufferSize) {
    (void)con;
    if (handle == NAME_HANDLE) {
        return att_read_callback_handle_blob((const uint8_t*)s_name, (uint16_t)strlen(s_name), offset, buffer,
                                             bufferSize);
    }
    if (handle == TX_CCCD_HANDLE) {
        uint16_t v = s_notify ? GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION : 0;
        return att_read_callback_handle_little_endian_16(v, offset, buffer, bufferSize);
    }
    return 0;
}

static int attWrite(hci_con_handle_t con, uint16_t handle, uint16_t transactionMode, uint16_t offset,
                    uint8_t* buffer, uint16_t bufferSize) {
    if (!s_conn.isLink(con)) {
        return ATT_ERROR_WRITE_NOT_PERMITTED;  // e.g. a BLE gamepad's GATT client
    }
    if (handle == RX_VALUE_HANDLE) {
        // One message per write; prepared/long writes are not used.
        if (transactionMode != ATT_TRANSACTION_MODE_NONE || offset != 0) {
            return ATT_ERROR_REQUEST_NOT_SUPPORTED;
        }
        if (bufferSize == 0 || bufferSize > LINK_SLOT_SIZE) {
            return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
        }
        // Tag with the connection generation so CPU1 can drop messages that
        // belong to a client that has since disconnected.
        uint8_t slot[RX_SLOT_SIZE];
        slot[0] = s_conn.generation();
        memcpy(slot + 1, buffer, bufferSize);
        s_rx.push(slot, (size_t)bufferSize + 1);  // drops (and counts) when full
        return 0;
    }
    if (handle == TX_CCCD_HANDLE) {
        if (bufferSize < 2) {
            return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
        }
        s_notify = (little_endian_read_16(buffer, 0) & GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION) != 0;
        if (s_notify && s_tx.used() > 0) {
            att_server_request_can_send_now_event(con);
        }
        return 0;
    }
    return ATT_ERROR_ATTRIBUTE_NOT_FOUND;
}

static void initOnBtstackThread(void* context) {
    (void)context;
    att_server_init(profile_data, attRead, attWrite);
    att_server_register_packet_handler(attPacketHandler);

    bd_addr_t nullAddr = {0};
    // ADV_IND (connectable, scannable), all channels, no filter
    gap_advertisements_set_params(ADV_INTERVAL, ADV_INTERVAL, 0, 0, nullAddr, 0x07, 0x00);
    gap_advertisements_set_data(sizeof(s_advData), s_advData);
    gap_scan_response_set_data(s_scanRespLen, s_scanResp);
    gap_advertisements_enable(1);
    s_started = true;
}

static void kickOnBtstackThread(void* context) {
    (void)context;
    hci_con_handle_t con = s_conn.handle();
    if (con != HCI_CON_HANDLE_INVALID && s_notify && s_tx.used() > 0) {
        att_server_request_can_send_now_event(con);
    }
}

// ---------------------------------------------------------------------------
// CPU1 API
// ---------------------------------------------------------------------------

static bool allocQueue(MsgQueue& q, uint16_t slots, uint16_t fallbackSlots, uint16_t slotSize, const char* what) {
    size_t got = 0;
    void* p = psramAlloc(MsgQueue::storageBytes(slots, slotSize), MsgQueue::storageBytes(fallbackSlots, slotSize),
                         &got, what);
    if (p == nullptr) {
        return false;
    }
    uint16_t n = (uint16_t)(got / ((size_t)slotSize + 2u));
    return q.init((uint8_t*)p, n, slotSize);
}

bool bleLinkBegin() {
    bleNameFromAddr(BP32.localBdAddress(), s_name, sizeof(s_name));

    if (!allocQueue(s_rx, RX_SLOTS, RX_SLOTS_FALLBACK, RX_SLOT_SIZE, "BLE RX queue") ||
        !allocQueue(s_tx, TX_SLOTS, TX_SLOTS_FALLBACK, LINK_SLOT_SIZE, "BLE TX queue")) {
        LOG_ERROR(TAG, "BLE link disabled: no memory for queues");
        return false;
    }

    // Advertising: flags (LE general discoverable, BR/EDR not supported) +
    // complete list of 128-bit service UUIDs. Scan response: complete name.
    size_t i = 0;
    s_advData[i++] = 2;
    s_advData[i++] = BLUETOOTH_DATA_TYPE_FLAGS;
    s_advData[i++] = 0x06;
    s_advData[i++] = 17;
    s_advData[i++] = BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS;
    memcpy(&s_advData[i], BLE_SERVICE_UUID_LE, 16);

    size_t nameLen = strlen(s_name);
    s_scanResp[0] = (uint8_t)(nameLen + 1);
    s_scanResp[1] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
    memcpy(&s_scanResp[2], s_name, nameLen);
    s_scanRespLen = (uint8_t)(nameLen + 2);

    s_initReg.callback = &initOnBtstackThread;
    s_initReg.context = nullptr;
    s_kickReg.callback = &kickOnBtstackThread;
    s_kickReg.context = nullptr;
    btstack_run_loop_execute_on_main_thread(&s_initReg);

    LOG_INFO(TAG, "BLE link %s: RX %u x %u B, TX %u x %u B", s_name, s_rx.capacity(), LINK_SLOT_SIZE,
             s_tx.capacity(), LINK_SLOT_SIZE);
    return true;
}

const char* bleLinkName() {
    return s_name;
}

bool bleLinkStarted() {
    return s_started;
}

bool bleLinkConnected() {
    return s_conn.connected();
}

bool bleLinkReady() {
    return s_conn.connected() && s_notify;
}

uint16_t bleLinkMtu() {
    return s_mtu;
}

uint32_t bleLinkConnectCount() {
    return s_connectCount;
}

uint32_t bleLinkDisconnectCount() {
    return s_disconnectCount;
}

size_t bleLinkReceive(uint8_t* buf, size_t cap) {
    uint8_t slot[RX_SLOT_SIZE];
    for (;;) {
        size_t n = s_rx.pop(slot, sizeof(slot));
        if (n == 0) {
            return 0;
        }
        if (slot[0] != s_conn.generation() || !s_conn.connected()) {
            s_rx.countDrop();  // written by a client that has disconnected
            continue;
        }
        size_t len = n - 1;
        if (len > cap) {
            s_rx.countDrop();
            continue;
        }
        memcpy(buf, slot + 1, len);
        return len;
    }
}

bool bleLinkSend(const uint8_t* msg, size_t len) {
    if (!bleLinkReady()) {
        return false;
    }
    return s_tx.push(msg, len);
}

uint16_t bleLinkTxFree() {
    return bleLinkReady() ? s_tx.freeSlots() : 0;
}

void bleLinkKick() {
    if (bleLinkReady() && s_tx.used() > 0) {
        btstack_run_loop_execute_on_main_thread(&s_kickReg);
    }
}

uint32_t bleLinkRxDropped() {
    return s_rx.dropped();
}

uint32_t bleLinkTxDropped() {
    return s_tx.dropped();
}
