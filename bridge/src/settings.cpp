#include "settings.h"

#include <Preferences.h>
#include <string.h>

namespace settings {

namespace {
constexpr const char* NS = "jrsbridge";
constexpr const char* KEY_TARGET = "target";
}  // namespace

void loadTarget(char* out, size_t outSize) {
    if (outSize == 0) {
        return;
    }
    out[0] = '\0';
    Preferences p;
    if (!p.begin(NS, true)) {
        return;  // namespace not created yet
    }
    if (p.isKey(KEY_TARGET)) {
        p.getString(KEY_TARGET, out, outSize);
    }
    p.end();
    out[outSize - 1] = '\0';
    if (strlen(out) > jrs::bridge::MAX_TARGET_LEN) {
        out[0] = '\0';
    }
}

bool saveTarget(const char* filter) {
    char current[jrs::bridge::MAX_TARGET_LEN + 1];
    loadTarget(current, sizeof(current));
    if (strcmp(current, filter ? filter : "") == 0) {
        return false;
    }
    Preferences p;
    if (!p.begin(NS, false)) {
        return false;
    }
    p.putString(KEY_TARGET, filter ? filter : "");
    p.end();
    return true;
}

}  // namespace settings
