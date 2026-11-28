#include "link_util.h"

#include <stdio.h>
#include <string.h>

#include "jrs/protocol.h"

namespace jrs {
namespace bridge {

namespace {

int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

char lower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }

bool equalsIgnoreCase(const char* a, const char* b) {
    while (*a && *b) {
        if (lower(*a) != lower(*b)) {
            return false;
        }
        a++;
        b++;
    }
    return *a == *b;
}

}  // namespace

bool isJrsDevice(bool advertisesService, const char* name) {
    if (advertisesService) {
        return true;
    }
    const size_t n = sizeof(JRS_BLE_NAME_PREFIX) - 1;
    return name && strncmp(name, JRS_BLE_NAME_PREFIX, n) == 0;
}

bool parseAddress(const char* text, uint8_t out[6]) {
    if (!text || strlen(text) != 17) {
        return false;
    }
    uint8_t msbFirst[6];
    for (int i = 0; i < 6; i++) {
        const char* p = text + i * 3;
        int hi = hexVal(p[0]);
        int lo = hexVal(p[1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        if (i < 5 && p[2] != ':' && p[2] != '-') {
            return false;
        }
        msbFirst[i] = (uint8_t)((hi << 4) | lo);
    }
    for (int i = 0; i < 6; i++) {
        out[i] = msbFirst[5 - i];
    }
    return true;
}

void formatAddress(const uint8_t addr[6], char* out, size_t outSize) {
    snprintf(out, outSize, "%02X:%02X:%02X:%02X:%02X:%02X", addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
}

bool matchesTarget(const char* filter, bool advertisesService, const char* name, const uint8_t addr[6]) {
    if (!isJrsDevice(advertisesService, name)) {
        return false;
    }
    if (!filter || filter[0] == '\0') {
        return true;
    }
    uint8_t want[6];
    if (parseAddress(filter, want)) {
        return addr && memcmp(want, addr, 6) == 0;
    }
    return name && equalsIgnoreCase(filter, name);
}

uint32_t Backoff::next() {
    uint32_t d = _next;
    _failures++;
    _next = (_next > _max / 2) ? _max : _next * 2;
    if (_next > _max) {
        _next = _max;
    }
    return d;
}

void RateMeter::update(uint32_t count, uint32_t nowMs) {
    if (!_started) {
        _started = true;
        _lastCount = count;
        _lastMs = nowMs;
        return;
    }
    const uint32_t dt = nowMs - _lastMs;
    if (dt < 1000) {
        return;
    }
    _rate = (float)(count - _lastCount) * 1000.0f / (float)dt;
    _lastCount = count;
    _lastMs = nowMs;
}

void formatUptime(uint32_t ms, char* out, size_t outSize) {
    uint32_t s = ms / 1000;
    uint32_t d = s / 86400;
    s %= 86400;
    unsigned h = (unsigned)(s / 3600);
    unsigned m = (unsigned)((s / 60) % 60);
    unsigned sec = (unsigned)(s % 60);
    if (d > 0) {
        snprintf(out, outSize, "%ud %02u:%02u:%02u", (unsigned)d, h, m, sec);
    } else {
        snprintf(out, outSize, "%u:%02u:%02u", h, m, sec);
    }
}

}  // namespace bridge
}  // namespace jrs
