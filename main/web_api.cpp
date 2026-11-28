// =============================================================================
// WiFi link API - Implementation
// =============================================================================
// Handlers run on the httpd task. Everything that touches control state goes
// through the CPU1 loop (/api/link mailbox) or uses thread-safe accessors
// (rings are lock-protected, params are single-word floats, OTA is mutexed).
// Large buffers live in PSRAM; JSON is streamed in small chunks.
// =============================================================================

#include "web_api.h"
#include "debug_log.h"
#include "ble_link.h"
#include "link_service.h"
#include "ota_manager.h"
#include "robot_control.h"
#include "robot_platform.h"
#include "wifi_manager.h"

#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
#include "robot_ota.h"
#include "robot_params.h"
#include "robot_telemetry.h"
#include "robot_util.h"

#include <ArduinoJson.h>
#include <math.h>
#include <stdarg.h>

using namespace jrs;
using namespace jrs::robot;

static const char* TAG = "WebAPI";

extern WiFiManager g_wifiManager;

static const size_t BLOB_SAMPLES_PER_CHUNK = 32;
static const size_t OTA_CHUNK = 4096;
static const size_t PARAMS_BODY_MAX = 2048;
static const uint32_t TELEMETRY_DEFAULT_MAX = 600;

static Sample* s_blobBuf = nullptr;    // PSRAM, BLOB_SAMPLES_PER_CHUNK samples
static uint8_t* s_otaBuf = nullptr;    // PSRAM, OTA_CHUNK bytes

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

namespace {

// Buffers small writes and sends them as HTTP chunks.
class ChunkWriter {
public:
    explicit ChunkWriter(httpd_req_t* req) : _req(req) {}
    ~ChunkWriter() { finish(); }

    void write(const char* s, size_t n) {
        while (n > 0) {
            size_t room = sizeof(_buf) - _len;
            size_t k = n < room ? n : room;
            memcpy(_buf + _len, s, k);
            _len += k;
            s += k;
            n -= k;
            if (_len == sizeof(_buf)) {
                flush();
            }
        }
    }
    void puts(const char* s) { write(s, strlen(s)); }
    void printf(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
        char tmp[160];
        va_list ap;
        va_start(ap, fmt);
        int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
        va_end(ap);
        if (n > 0) {
            write(tmp, (size_t)n < sizeof(tmp) ? (size_t)n : sizeof(tmp) - 1);
        }
    }
    void jsonString(const char* s, size_t n) {
        write("\"", 1);
        for (size_t i = 0; i < n && s[i] != '\0'; i++) {
            char c = s[i];
            if (c == '"' || c == '\\') {
                char e[2] = {'\\', c};
                write(e, 2);
            } else if ((unsigned char)c < 0x20) {
                printf("\\u%04x", (unsigned)(unsigned char)c);
            } else {
                write(&c, 1);
            }
        }
        write("\"", 1);
    }
    void jsonNumber(float v) {
        if (isfinite(v)) {
            printf("%.7g", (double)v);
        } else {
            puts("null");
        }
    }
    void flush() {
        if (_len > 0 && !_failed) {
            if (httpd_resp_send_chunk(_req, _buf, _len) != ESP_OK) {
                _failed = true;
            }
        }
        _len = 0;
    }
    void finish() {
        if (!_finished) {
            flush();
            if (!_failed) {
                httpd_resp_send_chunk(_req, nullptr, 0);
            }
            _finished = true;
        }
    }
    bool failed() const { return _failed; }

private:
    httpd_req_t* _req;
    char _buf[512];
    size_t _len = 0;
    bool _failed = false;
    bool _finished = false;
};

void setCommonHeaders(httpd_req_t* req, const char* type) {
    httpd_resp_set_type(req, type);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
}

uint32_t queryU32(httpd_req_t* req, const char* key, uint32_t def) {
    char query[96];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        return def;
    }
    char val[16];
    if (httpd_query_key_value(query, key, val, sizeof(val)) != ESP_OK) {
        return def;
    }
    return (uint32_t)strtoul(val, nullptr, 10);
}

esp_err_t sendJsonError(httpd_req_t* req, const char* httpStatus, uint8_t status, const char* error) {
    char body[128];
    snprintf(body, sizeof(body), "{\"ok\":false,\"status\":%u,\"error\":\"%s\"}", status, error);
    httpd_resp_set_status(req, httpStatus);
    setCommonHeaders(req, "application/json");
    httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

void writeParamJson(ChunkWriter& w, const ParamDef& d) {
    w.printf("{\"id\":%u,\"name\":", d.id);
    w.jsonString(d.name, strlen(d.name));
    w.puts(",\"value\":");
    w.jsonNumber(g_params.get(d.id));
    w.puts(",\"min\":");
    w.jsonNumber(d.min);
    w.puts(",\"max\":");
    w.jsonNumber(d.max);
    w.puts(",\"def\":");
    w.jsonNumber(d.def);
    w.puts(",\"unit\":");
    w.jsonString(d.unit, strlen(d.unit));
    w.printf(",\"flags\":%u}", d.flags);
}

// Receive exactly `len` bytes (retrying socket timeouts). Returns bytes read.
size_t recvAll(httpd_req_t* req, uint8_t* buf, size_t len) {
    size_t got = 0;
    int timeouts = 0;
    while (got < len) {
        int r = httpd_req_recv(req, (char*)buf + got, len - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 5) {
            continue;
        }
        if (r <= 0) {
            break;
        }
        got += (size_t)r;
    }
    return got;
}

}  // namespace

// ---------------------------------------------------------------------------
// POST /api/link
// ---------------------------------------------------------------------------

static esp_err_t apiLinkHandler(httpd_req_t* req) {
    size_t cap = 0;
    uint8_t* body = linkHttpAcquire(&cap);
    if (body == nullptr) {
        return sendJsonError(req, "503 Service Unavailable", ST_BUSY, "link busy");
    }
    if (req->content_len == 0 || req->content_len > cap) {
        linkHttpRelease();
        return sendJsonError(req, "413 Payload Too Large", ST_BAD_LENGTH, "body must be 1..4096 bytes");
    }
    size_t len = recvAll(req, body, req->content_len);
    if (len != req->content_len) {
        linkHttpRelease();
        return sendJsonError(req, "400 Bad Request", ST_BAD_LENGTH, "short body");
    }
    const uint8_t* resp = nullptr;
    size_t respLen = 0;
    if (!linkHttpRun(len, &resp, &respLen)) {
        linkHttpRelease();
        return sendJsonError(req, "504 Gateway Timeout", ST_TIMEOUT, "control loop did not respond");
    }
    setCommonHeaders(req, "application/octet-stream");
    httpd_resp_send(req, (const char*)resp, respLen);
    linkHttpRelease();
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// GET /api/info
// ---------------------------------------------------------------------------

static esp_err_t apiInfoHandler(httpd_req_t* req) {
    InfoPayload info;
    linkFillInfo(info);
    setCommonHeaders(req, "application/json");
    ChunkWriter w(req);
    w.printf("{\"protocol_version\":%u,\"sample_size\":%u,\"schema_hash\":%lu,\"schema_hash_hex\":\"%08lX\"",
             info.protocol_version, info.sample_size, (unsigned long)info.schema_hash,
             (unsigned long)info.schema_hash);
    w.printf(",\"sample_rate_hz\":%u,\"param_count\":%u,\"ring_capacity\":%lu", info.sample_rate_hz,
             info.param_count, (unsigned long)info.ring_capacity);
    w.printf(",\"ring_oldest_seq\":%lu,\"ring_newest_seq\":%lu,\"uptime_ms\":%lu",
             (unsigned long)info.ring_oldest_seq, (unsigned long)info.ring_newest_seq,
             (unsigned long)info.uptime_ms);
    w.printf(",\"link_mtu\":0,\"reset_reason\":%u,\"ota_state\":%u", info.reset_reason, info.ota_state);
    w.puts(",\"fw_version\":");
    w.jsonString(info.fw_version, sizeof(info.fw_version));
    w.puts(",\"build_date\":");
    w.jsonString(info.build_date, sizeof(info.build_date));
    w.puts(",\"name\":");
    w.jsonString(info.name, sizeof(info.name));
    w.puts(",\"running_partition\":");
    const char* part = otaRunningPartition();
    w.jsonString(part, strlen(part));
    w.printf(",\"mode\":%u,\"lease\":%s,\"estop\":%s", robotMode(), g_arbiter.leaseHeld() ? "true" : "false",
             g_arbiter.estopped() ? "true" : "false");
    String ip = g_wifiManager.getIP();
    w.printf(",\"wifi\":{\"enabled\":%s,\"connected\":%s,\"state\":%u,\"ip\":\"%s\",\"rssi\":%d}",
             paramI(P_WIFI_ENABLED) ? "true" : "false", g_wifiManager.isConnected() ? "true" : "false",
             g_wifiManager.getStateCode(), ip.c_str(), g_wifiManager.getRSSI());
    w.printf(",\"ble\":{\"started\":%s,\"connected\":%s,\"ready\":%s,\"mtu\":%u,\"streaming\":%s,\"telem_dropped\":%lu}}",
             bleLinkStarted() ? "true" : "false", bleLinkConnected() ? "true" : "false",
             bleLinkReady() ? "true" : "false", bleLinkMtu(), linkStreaming() ? "true" : "false",
             (unsigned long)linkTelemDropped());
    w.finish();
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// GET /api/telemetry?since=<seq>&max=<n>
// ---------------------------------------------------------------------------

static esp_err_t apiTelemetryHandler(httpd_req_t* req) {
    if (s_blobBuf == nullptr) {
        return sendJsonError(req, "503 Service Unavailable", ST_FAILED, "no buffer");
    }
    // max defaults to 600 samples (6 s); max=0 asks for everything retained.
    uint32_t since = queryU32(req, "since", 0);
    uint32_t max = queryU32(req, "max", TELEMETRY_DEFAULT_MAX);
    uint32_t oldest = g_telemetry.oldestSeq();
    uint32_t newest = g_telemetry.newestSeq();
    uint32_t first = 0;
    uint32_t count = planTelemetryBlob(oldest, newest, since, max, &first);

    TelemetryBlobHeader h;
    h.magic = TELEMETRY_BLOB_MAGIC;
    h.schema_hash = telemetry::SCHEMA_HASH;
    h.sample_size = (uint16_t)telemetry::SAMPLE_SIZE;
    h.reserved = 0;
    h.count = count;
    h.oldest_seq = oldest;
    h.newest_seq = newest;

    setCommonHeaders(req, "application/octet-stream");
    if (httpd_resp_send_chunk(req, (const char*)&h, sizeof(h)) != ESP_OK) {
        return ESP_FAIL;
    }
    // Exactly `count` samples follow. A sample overwritten while a slow
    // client downloads is sent zeroed (seq = 0) so the length stays right.
    uint32_t seq = first;
    uint32_t remaining = count;
    while (remaining > 0) {
        size_t n = remaining < BLOB_SAMPLES_PER_CHUNK ? remaining : BLOB_SAMPLES_PER_CHUNK;
        for (size_t i = 0; i < n; i++, seq++) {
            if (!g_telemetry.copySeq(seq, &s_blobBuf[i])) {
                memset(&s_blobBuf[i], 0, sizeof(Sample));
            }
        }
        if (httpd_resp_send_chunk(req, (const char*)s_blobBuf, n * sizeof(Sample)) != ESP_OK) {
            return ESP_FAIL;
        }
        remaining -= (uint32_t)n;
    }
    httpd_resp_send_chunk(req, nullptr, 0);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// GET /api/telemetry/schema
// ---------------------------------------------------------------------------

static esp_err_t apiSchemaHandler(httpd_req_t* req) {
    setCommonHeaders(req, "application/json");
    httpd_resp_send(req, telemetry::SCHEMA_JSON, telemetry::SCHEMA_JSON_LEN);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// GET /api/events?since=<index>
// ---------------------------------------------------------------------------

static esp_err_t apiEventsHandler(httpd_req_t* req) {
    uint32_t since = queryU32(req, "since", 0);
    setCommonHeaders(req, "application/json");
    ChunkWriter w(req);
    w.puts("[");
    bool firstItem = true;
    EventEntry batch[8];
    for (;;) {
        size_t n = g_events.copySince(since, batch, 8);
        if (n == 0) {
            break;
        }
        for (size_t i = 0; i < n; i++) {
            const EventEntry& e = batch[i];
            w.printf("%s{\"index\":%lu,\"t_ms\":%lu,\"code\":%u,\"name\":\"%s\",\"a\":", firstItem ? "" : ",",
                     (unsigned long)e.ev.index, (unsigned long)e.ev.t_ms, e.ev.code, eventName(e.ev.code));
            w.jsonNumber(e.ev.a);
            w.puts(",\"b\":");
            w.jsonNumber(e.ev.b);
            w.puts(",\"text\":");
            w.jsonString(e.text, e.textLen);
            w.puts("}");
            firstItem = false;
            since = e.ev.index;
        }
        if (w.failed()) {
            return ESP_FAIL;
        }
    }
    w.puts("]");
    w.finish();
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// GET / POST /api/params
// ---------------------------------------------------------------------------

static esp_err_t apiParamsGetHandler(httpd_req_t* req) {
    setCommonHeaders(req, "application/json");
    ChunkWriter w(req);
    w.puts("[");
    for (uint16_t i = 0; i < ParamRegistry::count(); i++) {
        if (i) {
            w.puts(",");
        }
        writeParamJson(w, *ParamRegistry::defByIndex(i));
    }
    w.puts("]");
    w.finish();
    return ESP_OK;
}

static esp_err_t apiParamsPostHandler(httpd_req_t* req) {
    if (req->content_len == 0 || req->content_len > PARAMS_BODY_MAX) {
        return sendJsonError(req, "413 Payload Too Large", ST_BAD_LENGTH, "body must be 1..2048 bytes");
    }
    char* body = (char*)psramAlloc(req->content_len + 1, 0, nullptr, "params body");
    if (body == nullptr) {
        return sendJsonError(req, "503 Service Unavailable", ST_FAILED, "no memory");
    }
    size_t len = recvAll(req, (uint8_t*)body, req->content_len);
    body[len] = '\0';
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, body, len);
    free(body);
    if (err || !doc.is<JsonObject>()) {
        return sendJsonError(req, "400 Bad Request", ST_BAD_ARG, "expected a JSON object {name: value}");
    }

    // Apply first, then answer with the same array shape as GET /api/params
    // (updated params only). Rejected names are logged and listed in the
    // X-JRS-Rejected header; if nothing could be applied the answer is 400.
    uint16_t updated[PARAM_COUNT];
    size_t nUpdated = 0;
    char rejected[160] = {0};
    size_t rejLen = 0;
    for (JsonPair kv : doc.as<JsonObject>()) {
        const char* name = kv.key().c_str();
        const ParamDef* d = ParamRegistry::defByName(name);
        uint8_t st = ST_UNKNOWN_PARAM;
        float applied = 0.0f;
        if (d != nullptr) {
            st = kv.value().is<float>() || kv.value().is<int>() || kv.value().is<bool>()
                     ? g_params.set(d->id, kv.value().as<float>(), &applied)
                     : ST_BAD_ARG;
        }
        if (st == ST_OK) {
            recordEvent(telemetry::EV_PARAM_SET, (float)d->id, applied, d->name);
            LOG_INFO(TAG, "Param %s = %.4f (WiFi)", d->name, applied);
            bool seen = false;
            for (size_t i = 0; i < nUpdated; i++) {
                seen = seen || updated[i] == d->id;
            }
            if (!seen && nUpdated < PARAM_COUNT) {
                updated[nUpdated++] = d->id;
            }
        } else {
            LOG_WARN(TAG, "Param %s rejected (status %u)", name, st);
            int n = snprintf(rejected + rejLen, sizeof(rejected) - rejLen, "%s%s", rejLen ? "," : "", name);
            if (n > 0 && rejLen + (size_t)n < sizeof(rejected)) {
                rejLen += (size_t)n;
            }
        }
    }
    if (nUpdated == 0 && rejLen > 0) {
        httpd_resp_set_hdr(req, "X-JRS-Rejected", rejected);
        return sendJsonError(req, "400 Bad Request", ST_UNKNOWN_PARAM, "no param applied (unknown name or bad value)");
    }
    setCommonHeaders(req, "application/json");
    if (rejLen) {
        httpd_resp_set_hdr(req, "X-JRS-Rejected", rejected);
    }
    ChunkWriter w(req);
    w.puts("[");
    for (size_t i = 0; i < nUpdated; i++) {
        if (i) {
            w.puts(",");
        }
        writeParamJson(w, *ParamRegistry::defById(updated[i]));
    }
    w.puts("]");
    w.finish();
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// POST /api/ota   (raw firmware .bin, header X-OTA-SHA256: <64 hex chars>)
// ---------------------------------------------------------------------------

static int hexNibble(char c) {
    if (c >= '0' && c <= '9') { return c - '0'; }
    if (c >= 'a' && c <= 'f') { return c - 'a' + 10; }
    if (c >= 'A' && c <= 'F') { return c - 'A' + 10; }
    return -1;
}

static bool parseSha256(const char* hex, uint8_t out[32]) {
    if (strlen(hex) != 64) {
        return false;
    }
    for (int i = 0; i < 32; i++) {
        int hi = hexNibble(hex[2 * i]);
        int lo = hexNibble(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

static const char* otaStatusHttp(uint8_t st) {
    switch (st) {
        case ST_BUSY:
        case ST_NOT_ALLOWED: return "409 Conflict";
        case ST_BAD_ARG:
        case ST_BAD_LENGTH: return "400 Bad Request";
        default: return "500 Internal Server Error";
    }
}

static esp_err_t apiOtaHandler(httpd_req_t* req) {
    if (s_otaBuf == nullptr) {
        return sendJsonError(req, "503 Service Unavailable", ST_FAILED, "no buffer");
    }
    char hex[72] = {0};
    uint8_t sha[32];
    if (httpd_req_get_hdr_value_str(req, "X-OTA-SHA256", hex, sizeof(hex)) != ESP_OK || !parseSha256(hex, sha)) {
        return sendJsonError(req, "400 Bad Request", ST_BAD_ARG, "missing or invalid X-OTA-SHA256 header");
    }
    uint32_t size = (uint32_t)req->content_len;
    // Hands the start to the control loop (motion-idle check, arm motors off,
    // wheels neutral, OTA mode) before any flash erase or write.
    uint8_t st = otaHttpBegin(size, sha);
    if (st != ST_OK) {
        const char* why = st == ST_NOT_ALLOWED ? "robot not motion idle (state machine running, wheels or arms moving)"
                          : st == ST_BUSY      ? "OTA session active, reboot pending, or control loop busy"
                          : st == ST_BAD_ARG   ? "bad image size"
                                               : "flash error";
        return sendJsonError(req, otaStatusHttp(st), st, why);
    }

    uint32_t offset = 0;
    int timeouts = 0;
    while (offset < size) {
        size_t want = size - offset < OTA_CHUNK ? size - offset : OTA_CHUNK;
        int r = httpd_req_recv(req, (char*)s_otaBuf, want);
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 10) {
            continue;
        }
        if (r <= 0) {
            otaHttpAbort(ST_FAILED);
            LOG_ERROR(TAG, "OTA upload interrupted at %lu/%lu bytes", (unsigned long)offset, (unsigned long)size);
            return ESP_FAIL;  // socket is gone
        }
        timeouts = 0;
        uint32_t received = 0;
        st = otaHttpData(offset, s_otaBuf, (size_t)r, &received);
        if (st != ST_OK) {
            otaHttpAbort(st);
            return sendJsonError(req, otaStatusHttp(st), st, "write failed (session aborted)");
        }
        offset += (uint32_t)r;
    }

    st = otaHttpEnd();
    if (st != ST_OK) {
        return sendJsonError(req, "400 Bad Request", st, "image verification failed (size/SHA-256/image check)");
    }
    setCommonHeaders(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;  // otaEnd() scheduled the reboot
}

// ---------------------------------------------------------------------------
// Registration
// ---------------------------------------------------------------------------

void webApiRegister(httpd_handle_t server) {
    if (s_blobBuf == nullptr) {
        s_blobBuf = (Sample*)psramAlloc(BLOB_SAMPLES_PER_CHUNK * sizeof(Sample), 0, nullptr, "telemetry blob");
    }
    if (s_otaBuf == nullptr) {
        s_otaBuf = (uint8_t*)psramAlloc(OTA_CHUNK, 0, nullptr, "OTA buffer");
    }

    struct Route {
        const char* uri;
        httpd_method_t method;
        esp_err_t (*handler)(httpd_req_t*);
    };
    static const Route routes[WEB_API_URI_COUNT] = {
        {"/api/link", HTTP_POST, apiLinkHandler},
        {"/api/info", HTTP_GET, apiInfoHandler},
        {"/api/telemetry", HTTP_GET, apiTelemetryHandler},
        {"/api/telemetry/schema", HTTP_GET, apiSchemaHandler},
        {"/api/events", HTTP_GET, apiEventsHandler},
        {"/api/params", HTTP_GET, apiParamsGetHandler},
        {"/api/params", HTTP_POST, apiParamsPostHandler},
        {"/api/ota", HTTP_POST, apiOtaHandler},
    };
    for (const Route& r : routes) {
        httpd_uri_t u = {};
        u.uri = r.uri;
        u.method = r.method;
        u.handler = r.handler;
        esp_err_t err = httpd_register_uri_handler(server, &u);
        if (err != ESP_OK) {
            LOG_ERROR(TAG, "Failed to register %s: %s", r.uri, esp_err_to_name(err));
        }
    }
    LOG_INFO(TAG, "Link API registered (/api/link, /api/info, /api/telemetry, /api/events, /api/params, /api/ota)");
}
