#pragma once

// =============================================================================
// Link Service - runs the portable link dispatcher on the robot
// =============================================================================
// One LinkSession per transport, both executed on the CPU1 control loop:
//   * BLE (Core2 bridge): messages from ble_link's RX queue; replies and
//     streams (TELEM, STATUS, EVENT, LOG, DUMP) go to its TX queue
//   * WiFi POST /api/link: the httpd task hands the request body to the loop
//     through a mailbox and waits for the collected synchronous replies
// The device RobotApi maps the dispatcher onto robot_control, params, the
// rings and the OTA manager. LOG lines are forwarded when the BLE client
// enabled them with STREAM_CONFIG.logs.
// =============================================================================

#include <Arduino.h>

#include "jrs/protocol.h"

// Allocate buffers, install the log hook. Call in setup() after bleLinkBegin().
void linkServiceBegin();

// CPU1, before robotControlPreUpdate(): BLE connect/disconnect handling,
// dispatch of received BLE messages, pending /api/link request.
void linkServicePoll();

// CPU1, once per loop after the control code: BLE streams and paced replies.
void linkServicePump();

// INFO / STATUS payloads (any task). link_mtu / telem_dropped are left 0.
void linkFillInfo(jrs::InfoPayload& info);
void linkFillStatus(jrs::StatusPayload& st);

// BLE live-stream counters for the dashboard.
uint32_t linkTelemDropped();
bool linkStreaming();

// ---- WiFi /api/link mailbox (httpd task) -----------------------------------
// linkHttpAcquire() takes the mailbox (serialises HTTP clients) and returns
// the request buffer; fill it with [u16 len][message]... and call
// linkHttpRun(), which waits for the control loop to process it. The
// response bytes stay valid until linkHttpRelease().
uint8_t* linkHttpAcquire(size_t* cap);
bool linkHttpRun(size_t reqLen, const uint8_t** resp, size_t* respLen);
void linkHttpRelease();
