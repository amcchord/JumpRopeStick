#pragma once

// =============================================================================
// BLE Link - JRS GATT server on BTstack (docs/protocol.md section 2.1)
// =============================================================================
// The robot is a BLE peripheral next to Bluepad32's gamepad host on the same
// BTstack instance (Bluepad32's own BLE service stays disabled):
//   service 4A520001-...  RX 4A520002 (write / write-without-response)
//                         TX 4A520003 (notify)
//   advertising: flags + 128-bit service UUID; scan response: "JRS-XXXX"
//   one client at a time (BTstack stops advertising while connected)
//
// Threading: BTstack is not thread-safe and runs on CPU0. ATT callbacks run
// on the BTstack thread and only touch lock-free queues and volatile state.
//   RX: BTstack thread -> MsgQueue -> bleLinkReceive() on CPU1
//   TX: bleLinkSend() on CPU1 -> MsgQueue -> drained on ATT_EVENT_CAN_SEND_NOW
// bleLinkKick() asks the BTstack thread (btstack_run_loop_execute_on_main_thread)
// to request a CAN_SEND_NOW event. Nothing here blocks the control loop.
// =============================================================================

#include <Arduino.h>

// Build the advertised name, allocate queues and schedule GATT/advertising
// setup on the BTstack thread. Call from setup() after Bluepad32 is set up.
bool bleLinkBegin();

const char* bleLinkName();       // "JRS-XXXX"
bool bleLinkStarted();           // GATT server + advertising running
bool bleLinkConnected();         // a client is connected
bool bleLinkReady();             // connected and TX notifications enabled
uint16_t bleLinkMtu();           // negotiated ATT MTU (23 until exchanged)

// Monotonic counters (BTstack thread increments; CPU1 compares).
uint32_t bleLinkConnectCount();
uint32_t bleLinkDisconnectCount();

// CPU1: pop one received message of the current client (0 = none).
// Messages written by a client that has since disconnected are dropped.
size_t bleLinkReceive(uint8_t* buf, size_t cap);

// CPU1: queue one message for notification. False when not ready or full.
bool bleLinkSend(const uint8_t* msg, size_t len);
uint16_t bleLinkTxFree();
void bleLinkKick();

uint32_t bleLinkRxDropped();
uint32_t bleLinkTxDropped();
