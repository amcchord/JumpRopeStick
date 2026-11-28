#pragma once

// =============================================================================
// Nose-Down Balance Module (X button)
// =============================================================================
// X from idle: (self-right if upside down) -> tip onto the nose -> PID
// balance with a pitch-gated arm ramp -> X again sweeps the arms back to Front.
// Moved out of sketch.cpp unchanged.
// =============================================================================

#include <Arduino.h>

enum NoseDownState { ND_IDLE, ND_SELF_RIGHTING, ND_TIPPING, ND_BALANCING, ND_EXITING };

// Run the nose-down state machine (call every loop iteration).
void processNoseDown();

NoseDownState noseDownState();
