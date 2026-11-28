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

// Run the nose-down state machine (call every loop iteration). The balance
// PID / arm commands and the tipping confirmation run only when `imuTicked`
// (a new 100 Hz IMU sample), unless param nd.legacy_rate = 1.
void processNoseDown(bool imuTicked);

NoseDownState noseDownState();

// Balance controller internals of the last balancing tick (telemetry).
// Returns false (outputs untouched) when not in ND_BALANCING.
bool noseDownBalanceTelemetry(float* error, float* pidOut, float* integral, float* ramp);
