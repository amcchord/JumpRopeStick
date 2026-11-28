#pragma once

// =============================================================================
// Arm Control Module
// =============================================================================
// Everything that commands the two RobStride arm motors from gamepad input
// (moved out of sketch.cpp):
//   - motor init / auto-zero / readiness (ensureMotorReady)
//   - d-pad trim and Sys "set mechanical zero" (processTrim)
//   - left stick jog/spread, L1 home presets, L3 smart home, R2 trigger
//     targets, Y/B/A button actions and the ground slap (processStickControl)
//   - commandArms(): target-space position command used by the state machines
//
// Target space: the right motor is mounted mirrored, so its command is
// negated before it is sent; a symmetric pose has equal left/right values.
// =============================================================================

#include <Arduino.h>

// Arm pose state shared with the self-right and nose-down state machines.
extern float g_trimTargetLeft;       // D-pad trim offset, left arm (rad)
extern float g_trimTargetRight;      // D-pad trim offset, right arm (rad)
extern float g_armBasePosition;      // Accumulated Y-axis jog position (rad)
extern float g_armZeroOffset;        // Accumulated zero-point offset from L3 resets
extern int g_armHomePresetIndex;     // Current home preset (0-3)

// Resolve the CAN ID for the "left"/"right" motor (role assignment, else
// discovery order). 0 = none.
uint8_t resolveLeftMotorId();
uint8_t resolveRightMotorId();

// Command both arm motors to target positions (target space).
void commandArms(float leftTarget, float rightTarget);

// Motor trim processing (d-pad nudge + Sys zero) and controller-loss safety.
void processTrim();

// Left stick / L1 / L3 / R2 / Y-B-A arm control (incl. ground slap).
void processStickControl();

// True while the ground slap animation runs.
bool armGroundSlapRunning();

// Last commanded arm positions (target space).
void armLastTargets(float* left, float* right);

// Reset home preset, jog, zero offset and trim (as at self-right completion).
void armResetPoseState();

// Stop both arm motors (slack) and force re-init on the next command.
void armStopMotors(const char* reason);

// Push motor tuning params to running motors if changed via the web UI.
void armPushMotorParamsIfDirty();

// Periodic motor speed parameter readback (debug, every 5 s).
void armPollParamReadback();
