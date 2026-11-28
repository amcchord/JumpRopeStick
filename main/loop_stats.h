#pragma once

// =============================================================================
// Loop Timing Instrumentation
// =============================================================================
// Accumulates per-section and total loop times and logs a summary every 2 s
// (moved out of sketch.cpp unchanged).
// =============================================================================

#include <Arduino.h>

enum LoopSection {
    LOOP_SECTION_M5 = 0,
    LOOP_SECTION_CTRL,
    LOOP_SECTION_MOTOR,
    LOOP_SECTION_WIFI,
    LOOP_SECTION_DISPLAY,
    LOOP_SECTION_COUNT
};

// Add time spent in one section of this loop iteration.
void loopStatsAdd(LoopSection section, unsigned long us);

// End of a loop iteration: total time, max, and the periodic 2 s log.
void loopStatsEnd(unsigned long loopStartUs);
