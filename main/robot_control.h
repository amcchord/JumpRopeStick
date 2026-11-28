#pragma once

// =============================================================================
// Robot Control Module - mode, safety, input arbitration, telemetry
// =============================================================================
// Glue between the gamepad state machines and the link (docs/protocol.md 3):
//   - owns the telemetry ring, event ring and control arbiter (lease/e-stop)
//   - picks the active input every loop (link lease > first physical gamepad);
//     e-stop, OTA and lease loss present a *disconnected* input, so the
//     existing gamepad-disconnect handling stops the arms and aborts the
//     state machines
//   - link ACTIONs become one-shot request flags consumed by the state
//     machines exactly like a button press (X, Select, Sys)
//   - ARM_TARGET / DRIVE overrides, "arms slack" hold after MOTORS_OFF or
//     lease loss (released by the next arm input)
//   - computes the telemetry mode, records events and one telemetry Sample
//     per 100 Hz IMU tick
// All functions are for the CPU1 control loop unless noted.
// =============================================================================

#include <Arduino.h>

#include "jrs/protocol.h"
#include "robot_arbiter.h"
#include "robot_telemetry.h"

extern jrs::robot::TelemetryRing g_telemetry;
extern jrs::robot::EventRing g_events;
extern jrs::robot::ControlArbiter g_arbiter;

// Set by the OTA manager while a firmware update session is open (any task).
extern volatile bool g_otaActive;
// Set by the BLE link while a client (the Core2 bridge) is connected.
extern volatile bool g_linkClientConnected;

// Allocate rings (PSRAM), record EV_BOOT. Call early in setup().
void robotControlBegin();

// Record an event (any task).
void recordEvent(uint16_t code, float a = 0.0f, float b = 0.0f, const char* text = nullptr);

// Before the control code each loop: lease expiry, human override, e-stop /
// OTA / lease-loss effects, gamepad + WiFi events, active input selection.
void robotControlPreUpdate();

// After the control code each loop: mode tracking, telemetry sample (when
// the IMU ticked), motor fault edges; clears unconsumed request flags.
void robotControlPostUpdate(bool imuTicked);

// ---- Request flags (link ACTIONs -> state machines) -----------------------
enum RobotRequest : uint32_t {
    REQ_X = 1u << 0,       // X press   (nose-down start / exit)
    REQ_SELECT = 1u << 1,  // Select    (self-right)
    REQ_SYS = 1u << 2,     // Sys       (set mechanical zero)
};
bool robotConsumeRequest(uint32_t req);

// ---- Gates -----------------------------------------------------------------
// False while e-stopped, during OTA, or while the arms are held slack.
bool armsCommandAllowed();

// ---- Link ARM_TARGET override ---------------------------------------------
// Applied by the main loop instead of stick control while no state machine runs.
bool robotArmOverrideActive();
void robotApplyArmOverride();

// ---- State for other modules / tasks --------------------------------------
uint8_t robotMode();              // telemetry::Mode (any task)
bool robotIsIdle();               // mode == MODE_IDLE (any task)
// Motion idle (any task; computed each loop): no state machine running,
// wheel outputs within +-0.02, arm velocities below 0.3 rad/s. Required for
// OTA, REBOOT, WiFi on/off and confirming new firmware.
bool robotMotionIdle();
// CPU1: stop arm motors, clear link overrides, force the wheels neutral.
// Called by the OTA manager before a session opens.
void robotPrepareForOta();
bool robotMotorsActive();         // state machine running, arm motor enabled or wheels moving
uint8_t robotInputSource();       // telemetry::Input

// ---- Link entry points (called by the dispatcher on CPU1) -----------------
void robotSetVirtualGamepad(const jrs::GamepadPayload& g);
void robotSetArmTarget(float left, float right);
void robotSetDrive(float left, float right);
// ACT_BALANCE_START/STOP, ACT_SELF_RIGHT, ACT_ARMS_HOME, ACT_SET_ZERO,
// ACT_MOTORS_OFF -> jrs::Status
uint8_t robotAction(uint8_t action, float arg0, float arg1);
