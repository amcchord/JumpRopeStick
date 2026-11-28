#pragma once

// =============================================================================
// WiFi link API (docs/protocol.md section 2.3) on the dashboard's httpd
// =============================================================================
//   POST /api/link              [u16 len][message]... -> synchronous replies
//   GET  /api/info              INFO as JSON + WiFi/BLE state
//   GET  /api/telemetry         ?since=<seq>&max=<n> -> TelemetryBlobHeader + samples
//   GET  /api/telemetry/schema  canonical schema JSON
//   GET  /api/events            ?since=<index> -> JSON array
//   GET  /api/params            JSON array
//   POST /api/params            {"nd.kp": 1.2, ...} -> JSON array of updated params
//   POST /api/ota               raw .bin, header X-OTA-SHA256: <hex>
// =============================================================================

#include <esp_http_server.h>

// Number of URI handlers registered by webApiRegister().
static const int WEB_API_URI_COUNT = 8;

// Allocate buffers and register the handlers on a running server.
void webApiRegister(httpd_handle_t server);
