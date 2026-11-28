// =============================================================================
// Persistent bridge settings (NVS via Arduino Preferences)
// =============================================================================
#pragma once

#include <stddef.h>

#include "core/bridge_types.h"

namespace settings {

// Saved BRIDGE_CONNECT filter ("" = first JRS robot). out >= MAX_TARGET_LEN + 1.
void loadTarget(char* out, size_t outSize);
// Returns true if the stored value changed.
bool saveTarget(const char* filter);

}  // namespace settings
