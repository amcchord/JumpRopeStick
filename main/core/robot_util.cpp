// Portable helpers (see robot_util.h).
#include "robot_util.h"

#include <stdio.h>
#include <string.h>

#include "jrs/telemetry_schema.h"

namespace jrs {
namespace robot {

void formatBuildDate(const char* cDate, char* out, size_t cap) {
    if (cap == 0) {
        return;
    }
    out[0] = '\0';
    if (cDate == nullptr) {
        return;
    }
    static const char* const MONTHS[12] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                           "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    char mon[4] = {0};
    int day = 0;
    int year = 0;
    if (sscanf(cDate, "%3s %d %d", mon, &day, &year) == 3) {
        for (int m = 0; m < 12; m++) {
            if (strcmp(mon, MONTHS[m]) == 0 && day >= 1 && day <= 31 && year >= 1970 && year <= 9999) {
                snprintf(out, cap, "%04d-%02d-%02d", year, m + 1, day);
                return;
            }
        }
    }
    snprintf(out, cap, "%s", cDate);
}

void bleNameFromAddr(const uint8_t addr[6], char* out, size_t cap) {
    snprintf(out, cap, "JRS-%02X%02X", addr[4], addr[5]);
}

uint8_t computeMode(bool otaActive, bool estopped, uint8_t noseDownPhase, uint8_t selfRightPhase, bool groundSlap) {
    using namespace telemetry;
    if (otaActive) {
        return MODE_OTA;
    }
    if (estopped) {
        return MODE_ESTOP;
    }
    switch (noseDownPhase) {
        case NDP_SELF_RIGHTING: return MODE_ND_SELF_RIGHT;
        case NDP_TIPPING: return MODE_ND_TIPPING;
        case NDP_BALANCING: return MODE_ND_BALANCING;
        case NDP_EXITING: return MODE_ND_EXITING;
        default: break;
    }
    switch (selfRightPhase) {
        case SRP_PREP: return MODE_SELF_RIGHT_PREP;
        case SRP_PUSH:
        case SRP_DONE: return MODE_SELF_RIGHT_PUSH;
        default: break;
    }
    if (groundSlap) {
        return MODE_GROUND_SLAP;
    }
    return MODE_IDLE;
}

uint32_t planTelemetryBlob(uint32_t oldest, uint32_t newest, uint32_t since, uint32_t max, uint32_t* first) {
    *first = 0;
    if (newest == 0 || since >= newest) {
        return 0;
    }
    uint32_t start = since + 1;
    if (start < oldest) {
        start = oldest;
    }
    uint32_t count = newest - start + 1;
    if (max > 0 && count > max) {
        count = max;
    }
    *first = start;
    return count;
}

bool LinkConnFilter::onConnected(uint16_t handle, bool robotIsPeripheral) {
    if (!robotIsPeripheral || handle == NONE || _handle != NONE) {
        return false;  // gamepad (robot = central), invalid, or a link already exists
    }
    _gen = (uint8_t)(_gen + 1);
    _handle = handle;
    return true;
}

bool LinkConnFilter::onDisconnected(uint16_t handle) {
    if (!isLink(handle)) {
        return false;
    }
    _handle = NONE;
    return true;
}

}  // namespace robot
}  // namespace jrs
