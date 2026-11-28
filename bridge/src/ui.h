// =============================================================================
// Core2 screen + touch buttons (runs in Arduino loop(), lowest priority)
// =============================================================================
//   A (left)    tap        E-STOP: ACTION{ACT_ESTOP} to the robot (no host needed)
//   B (middle)  hold 1 s   clear e-stop: ACTION{ACT_CLEAR_ESTOP}
//   C (right)   tap        next screen (LINK <-> STATS)
//               hold 1 s   force reconnect (drop link, re-enable auto-connect, rescan)
// Rendering: full-frame sprite in PSRAM pushed at <= 10 Hz (flicker-free).
// =============================================================================
#pragma once

namespace ui {

void begin();
void loop();

}  // namespace ui
