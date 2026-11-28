#pragma once

// =============================================================================
// Self-Right Module (Select button)
// =============================================================================
// Arms to the "Up" prep pose (touches the ground when inverted), then push
// past Front to flip the robot, then reset arm state to Front.
// Moved out of sketch.cpp unchanged.
// =============================================================================

#include <Arduino.h>

enum SelfRightState { SR_IDLE, SR_PREP, SR_PUSH, SR_DONE };

// Run the self-right state machine (call every loop iteration).
void processSelfRight();

SelfRightState selfRightState();
