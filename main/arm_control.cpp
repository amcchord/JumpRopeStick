// =============================================================================
// Arm Control Module - Implementation (moved from sketch.cpp)
// =============================================================================

#include "arm_control.h"
#include "config.h"
#include "debug_log.h"
#include "controller_manager.h"
#include "motor_manager.h"
#include "robstride_protocol.h"
#include "settings_manager.h"
#include "robot_platform.h"
#include "robot_control.h"

#include <esp_system.h>

using namespace jrs;
using namespace jrs::robot;

// Last commanded positions in target space (telemetry arm_*_tgt_rad)
static float s_lastTargetLeft = 0.0f;
static float s_lastTargetRight = 0.0f;

extern MotorManager g_motorManager;
extern SettingsManager g_settingsManager;

// ---------------------------------------------------------------------------
// Motor trim state (extern-accessible for display_manager)
// ---------------------------------------------------------------------------
float g_trimTargetLeft = 0.0f;
float g_trimTargetRight = 0.0f;

// Edge detection for d-pad and misc buttons
static uint8_t s_prevDpad = 0;
static uint16_t s_prevMiscButtons = 0;

// Repeat rate: time between trim steps while d-pad is held (ms)
static const unsigned long TRIM_REPEAT_MS = 150;
static unsigned long s_lastTrimStepMs = 0;

// Debounce for Sys button (ms)
static const unsigned long SYS_DEBOUNCE_MS = 500;
static unsigned long s_lastSysMs = 0;

// Track which motor CAN IDs have been initialized for trim.
// Stored as CAN IDs (not bools) so we can detect when a motor changes.
static uint8_t s_trimInitLeftId = 0;
static uint8_t s_trimInitRightId = 0;

// Track which motors have been auto-zeroed at startup.
// On first connect we assume arms are in front and set mechanical zero.
// These are NEVER reset (except on reboot) so we only zero once.
static uint8_t s_autoZeroedLeftId = 0;
static uint8_t s_autoZeroedRightId = 0;

// Track previous controller connection state for disconnect detection
static bool s_controllerWasConnected = false;


// ---------------------------------------------------------------------------
// Arm preset definitions
// ---------------------------------------------------------------------------
struct ArmPreset {
    float leftPos;
    float rightPos;   // In target space (before right motor negation)
    const char* name;
};

// Home positions that L1 cycles through
static const ArmPreset HOME_PRESETS[] = {
    {  0.0f,    0.0f,   "Front" },
    { -1.79f,  -1.79f,  "Up" },
    { -3.54f,  -3.54f,  "Back" },
    {  0.0f,   -3.54f,  "L-Front/R-Back" },
};
static const int HOME_PRESET_COUNT = 4;

// R2 trigger target for each home preset (at full pull)
static const ArmPreset TRIGGER_TARGETS[] = {
    { -1.79f,  -1.79f,  "Up" },             // Front -> Up
    {  0.65f,  -4.25f,  "Stand" },           // Up -> Stand on Arms
    { -1.79f,  -1.79f,  "Up" },             // Back -> Up
    { -3.54f,   0.0f,   "R-Front/L-Back" }, // L-front/R-back -> swap
};


// ---------------------------------------------------------------------------
// Stick control state
// ---------------------------------------------------------------------------
float g_armBasePosition = 0.0f;          // Accumulated Y-axis jog position (rad)
static unsigned long s_lastStickUpdateMs = 0; // Rate limiter
static uint16_t s_prevButtons = 0;            // For button edge detection
int g_armHomePresetIndex = 0;             // Current home preset (0-3)
float g_armZeroOffset = 0.0f;            // Accumulated zero-point offset from L3 resets

// ---------------------------------------------------------------------------
// Ground Slap state machine (triggered by button mode 3)
// ---------------------------------------------------------------------------
// Oscillates arms between -0.10 and +0.10 rad, 3 cycles, ending at 0.0
static const int GROUND_SLAP_CYCLES = 3;
static const float GROUND_SLAP_AMP = 0.10f;
static const unsigned long GROUND_SLAP_HALF_MS = 75; // time per half-cycle

enum GroundSlapState { GS_IDLE, GS_RUNNING };
static GroundSlapState s_groundSlapState = GS_IDLE;
static unsigned long s_groundSlapMs = 0;    // timestamp of last phase change
static int s_groundSlapPhase = 0;           // 0..5 for 3 cycles (2 phases each)
static const int GROUND_SLAP_TOTAL_PHASES = GROUND_SLAP_CYCLES * 2;

// ---------------------------------------------------------------------------
// Motor trim processing
// ---------------------------------------------------------------------------
// D-pad bitmask values (from Bluepad32):
//   Up=1, Down=2, Right=4, Left=8
// Misc button bitmask:
//   System=0x01
// ---------------------------------------------------------------------------

// Auto-zero on first motor init is only safe after a power-on reset.
static bool armAutoZeroAllowed() {
    static const bool s_allowed = (esp_reset_reason() == ESP_RST_POWERON);
    return s_allowed;
}

static void initMotorForTrim(uint8_t motorId, bool setZero, const char* note = nullptr) {
    // Stop motor first to ensure clean RESET state, clearing any faults
    g_motorManager.stopMotor(motorId, true);
    delay(10);

    // On first connect, assume arms are in front and set current position as zero
    if (setZero) {
        g_motorManager.setMechanicalZero(motorId);
        LOG_INFO("Trim", "Auto-zeroed motor %d (arms assumed in front)", motorId);
        delay(10);
    }

    // Set run mode to Position PP (interpolated position control)
    g_motorManager.writeUint8Param(motorId, RobstrideParam::RUN_MODE,
                                   RobstrideMode::POSITION_PP);
    delay(10);

    // Set PP mode parameters:
    //   PP_SPEED        - max velocity during profiled move
    //   PP_ACCELERATION  - accel/decel rate (higher = snappier)
    //   LIMIT_CUR       - motor current limit
    //   LIMIT_SPD       - general safety speed backstop
    float spdLimit = g_settingsManager.getMotorSpeedLimit();
    float accel    = g_settingsManager.getMotorAcceleration();
    float curLimit = g_settingsManager.getMotorCurrentLimit();
    g_motorManager.writeFloatParam(motorId, RobstrideParam::LIMIT_CUR, curLimit);
    delay(10);
    g_motorManager.writeFloatParam(motorId, RobstrideParam::PP_SPEED, spdLimit);
    delay(10);
    g_motorManager.writeFloatParam(motorId, RobstrideParam::PP_ACCELERATION, accel);
    delay(10);
    g_motorManager.writeFloatParam(motorId, RobstrideParam::LIMIT_SPD, spdLimit);
    delay(10);

    // Enable the motor
    g_motorManager.enableMotor(motorId);
    recordEvent(telemetry::EV_MOTOR_INIT, (float)motorId, setZero ? 1.0f : 0.0f, note);
    LOG_INFO("Trim", "Init motor %d (stop%s->PP->enable, spd=%.1f accel=%.1f cur=%.1f)",
             motorId, setZero ? "->zero" : "", spdLimit, accel, curLimit);
}

// Check if a motor is in RUNNING state. If not (e.g. after power cycle),
// re-initialize it for trim. Returns true if the motor is ready.
// autoZeroTracker persists across reconnects (never reset) so we only
// set mechanical zero once per boot, assuming arms start in front.
static bool ensureMotorReady(uint8_t motorId, uint8_t& initTracker,
                             uint8_t& autoZeroTracker) {
    // Arms held slack (e-stop, OTA, MOTORS_OFF, lease loss): no (re)init
    if (!armsCommandAllowed()) {
        return false;
    }

    int idx = -1;
    for (int i = 0; i < g_motorManager.getMotorCount(); i++) {
        if (g_motorManager.getMotorId(i) == motorId) {
            idx = i;
            break;
        }
    }

    // Motor not found on bus -- can't trim
    if (idx < 0) {
        return false;
    }

    const RobstrideMotorStatus& status = g_motorManager.getMotorStatus(idx);

    // If motor is stale (no recent feedback), skip
    if (status.stale) {
        return false;
    }

    // If motor is already running and we've initialized this ID, it's ready
    if (status.enabled && initTracker == motorId) {
        return true;
    }

    // Motor is not running (RESET after power cycle, fault, etc.) -- re-init
    // Only set mechanical zero on the very first initialization after boot,
    // and only after a POWER-ON reset (arms placed in front by the operator).
    // After a software reset (OTA, REBOOT, rollback, panic, watchdog,
    // brownout) the motors kept power and their zero while the arms may hang
    // at any angle: keep the existing zero (Sys still re-zeroes manually).
    bool firstInit = (autoZeroTracker != motorId);
    bool needsZero = firstInit && armAutoZeroAllowed();
    if (firstInit && !needsZero) {
        LOG_WARN("Trim", "Motor %d: no auto-zero after reset reason %d -- keeping the motor's zero (press Sys to re-zero)",
                 motorId, (int)esp_reset_reason());
    }
    initMotorForTrim(motorId, needsZero, (firstInit && !needsZero) ? "zero kept: not a power-on reset" : nullptr);
    initTracker = motorId;
    if (firstInit) {
        autoZeroTracker = motorId;
    }
    return true;
}

// Resolve the CAN ID for the "left" motor.
// Uses the explicit role assignment if set, otherwise falls back to motor index 0.
uint8_t resolveLeftMotorId() {
    uint8_t id = g_motorManager.getLeftMotorId();
    if (id > 0) {
        return id;
    }
    // Fallback: use first discovered motor if available
    if (g_motorManager.getMotorCount() >= 1) {
        return g_motorManager.getMotorId(0);
    }
    return 0;
}

// Resolve the CAN ID for the "right" motor.
// Uses the explicit role assignment if set, otherwise falls back to motor index 1.
uint8_t resolveRightMotorId() {
    uint8_t id = g_motorManager.getRightMotorId();
    if (id > 0) {
        return id;
    }
    // Fallback: use second discovered motor if available
    if (g_motorManager.getMotorCount() >= 2) {
        return g_motorManager.getMotorId(1);
    }
    return 0;
}

// Forward declaration
static void sendMotorPosition(uint8_t motorId, float position);

void processTrim() {
    // Active input: first connected gamepad, or the link's virtual gamepad
    // (disconnected while e-stopped / OTA / right after a lease loss)
    const ControllerState& state = g_controllerManager.getActiveState();
    if (!state.connected) {
        // Safety: if controller just disconnected, stop all motors so they go slack
        if (s_controllerWasConnected) {
            uint8_t leftId = resolveLeftMotorId();
            uint8_t rightId = resolveRightMotorId();
            if (leftId > 0) {
                g_motorManager.stopMotor(leftId, false);
                LOG_INFO("Trim", "Controller lost -- stopped left motor (ID %d)", leftId);
            }
            if (rightId > 0) {
                g_motorManager.stopMotor(rightId, false);
                LOG_INFO("Trim", "Controller lost -- stopped right motor (ID %d)", rightId);
            }
            // Reset trim and stick state so motors get re-initialized on reconnect
            s_trimInitLeftId = 0;
            s_trimInitRightId = 0;
            g_trimTargetLeft = 0.0f;
            g_trimTargetRight = 0.0f;
            g_armBasePosition = 0.0f;
            g_armZeroOffset = 0.0f;
            g_armHomePresetIndex = 0;
            s_controllerWasConnected = false;
            // Input lost (disconnect, e-stop, OTA, lease loss): a ground slap
            // in progress is abandoned so the mode cannot stick at ground_slap.
            if (s_groundSlapState == GS_RUNNING) {
                s_groundSlapState = GS_IDLE;
                LOG_INFO("Stick", "Ground slap aborted -- input lost");
            }
        }
        s_prevDpad = 0;
        s_prevMiscButtons = 0;
        return;
    }

    // Track that a controller is connected (for disconnect detection)
    s_controllerWasConnected = true;

    uint8_t dpad = state.dpad;
    uint16_t misc = state.miscButtons;

    // Detect rising edges for Sys button (edge-triggered, not repeating)
    uint16_t miscPressed = misc & ~s_prevMiscButtons;

    // Update previous state for next frame
    s_prevDpad = dpad;
    s_prevMiscButtons = misc;

    unsigned long now = millis();

    // Resolve motor IDs (explicit role or fallback to discovered index)
    uint8_t leftId = resolveLeftMotorId();
    uint8_t rightId = resolveRightMotorId();

    // --- D-pad: nudge motors (repeats while held) ---
    // Any d-pad direction currently held triggers a trim step,
    // rate-limited by TRIM_REPEAT_MS.
    if (dpad & 0x0F) {
        if (now - s_lastTrimStepMs >= TRIM_REPEAT_MS) {
            // D-pad Up: nudge left motor positive
            if (dpad & 0x01) {
                if (leftId > 0 && ensureMotorReady(leftId, s_trimInitLeftId, s_autoZeroedLeftId)) {
                    g_trimTargetLeft += TRIM_STEP_RAD;
                    sendMotorPosition(leftId, g_trimTargetLeft);
                    LOG_INFO("Trim", "Left motor (ID %d) target: %.3f rad", leftId, g_trimTargetLeft);
                }
            }

            // D-pad Down: nudge left motor negative
            if (dpad & 0x02) {
                if (leftId > 0 && ensureMotorReady(leftId, s_trimInitLeftId, s_autoZeroedLeftId)) {
                    g_trimTargetLeft -= TRIM_STEP_RAD;
                    sendMotorPosition(leftId, g_trimTargetLeft);
                    LOG_INFO("Trim", "Left motor (ID %d) target: %.3f rad", leftId, g_trimTargetLeft);
                }
            }

            // D-pad Right: nudge right motor positive
            if (dpad & 0x04) {
                if (rightId > 0 && ensureMotorReady(rightId, s_trimInitRightId, s_autoZeroedRightId)) {
                    g_trimTargetRight += TRIM_STEP_RAD;
                    sendMotorPosition(rightId, -g_trimTargetRight);
                    LOG_INFO("Trim", "Right motor (ID %d) target: %.3f rad", rightId, g_trimTargetRight);
                }
            }

            // D-pad Left: nudge right motor negative
            if (dpad & 0x08) {
                if (rightId > 0 && ensureMotorReady(rightId, s_trimInitRightId, s_autoZeroedRightId)) {
                    g_trimTargetRight -= TRIM_STEP_RAD;
                    sendMotorPosition(rightId, -g_trimTargetRight);
                    LOG_INFO("Trim", "Right motor (ID %d) target: %.3f rad", rightId, g_trimTargetRight);
                }
            }

            s_lastTrimStepMs = now;
        }
    }

    // --- Sys button: set mechanical zero on both motors (edge + debounce) ---
    // (link ACT_SET_ZERO arrives as a one-shot Sys request)
    if (((miscPressed & 0x01) || robotConsumeRequest(REQ_SYS)) && (now - s_lastSysMs >= SYS_DEBOUNCE_MS)) {
        // Reset all position state FIRST so processStickControl() won't
        // immediately send a stale offset against the new zero
        g_trimTargetLeft = 0.0f;
        g_trimTargetRight = 0.0f;
        g_armBasePosition = 0.0f;
        g_armZeroOffset = 0.0f;
        g_armHomePresetIndex = 0;

        // Send set-mechanical-zero commands
        if (leftId > 0) {
            g_motorManager.setMechanicalZero(leftId);
            LOG_INFO("Trim", "Set mechanical zero on left motor (ID %d)", leftId);
        }
        if (rightId > 0) {
            g_motorManager.setMechanicalZero(rightId);
            LOG_INFO("Trim", "Set mechanical zero on right motor (ID %d)", rightId);
        }

        // Give the motors time to process the zero-set before sending position
        delay(250);

        // Command motors to hold at position 0 (the new zero)
        if (leftId > 0) {
            sendMotorPosition(leftId, 0.0f);
        }
        if (rightId > 0) {
            sendMotorPosition(rightId, 0.0f);
        }

        s_lastSysMs = now;
        LOG_INFO("Trim", "All position state reset to zero.");
    }
}

// ---------------------------------------------------------------------------
// Helper: send position command to a single motor, always including speed.
// In POSITION_PP mode the motor's trajectory planner uses PP_SPEED (0x7024)
// to cap the velocity during profiled moves. LIMIT_SPD (0x7017) is a general
// safety limit and does NOT control the PP profiler speed.
// We write PP_SPEED before every position command so the user's speed setting
// is always respected, even after a motor fault/reconnect.
// ---------------------------------------------------------------------------
static void sendMotorPosition(uint8_t motorId, float position) {
    if (!armsCommandAllowed()) {
        return;
    }
    if (motorId == resolveLeftMotorId()) {
        s_lastTargetLeft = position;
    } else if (motorId == resolveRightMotorId()) {
        s_lastTargetRight = -position;  // target space
    }
    float spd = g_settingsManager.getMotorSpeedLimit();
    g_motorManager.writeFloatParam(motorId, RobstrideParam::PP_SPEED, spd);
    g_motorManager.writeFloatParam(motorId, RobstrideParam::LOC_REF, position);
}

// ---------------------------------------------------------------------------
// Execute a button action based on its configured mode
// ---------------------------------------------------------------------------
static void executeButtonAction(uint8_t mode, float posLeft, float posRight, const char* btnName) {
    switch (mode) {
        case BTN_MODE_POSITION:
            // Position mode is handled as a HOLD -- see button hold logic below.
            // This case only fires on edge for non-hold modes.
            break;

        case BTN_MODE_FORWARD_360:
            // Full forward rotation from current position
            g_armBasePosition += TWO_PI;
            LOG_INFO("Stick", "%s: forward 360 (base=%.2f)", btnName, g_armBasePosition);
            break;

        case BTN_MODE_BACKWARD_360:
            // Full backward rotation from current position
            g_armBasePosition -= TWO_PI;
            LOG_INFO("Stick", "%s: backward 360 (base=%.2f)", btnName, g_armBasePosition);
            break;

        case BTN_MODE_GROUND_SLAP:
            // Start ground slap sequence
            g_armBasePosition = 0.0f;
            g_armZeroOffset = 0.0f;
            g_trimTargetLeft = 0.0f;
            g_trimTargetRight = 0.0f;
            g_armHomePresetIndex = 0;  // reset to Front
            s_groundSlapPhase = 0;
            s_groundSlapMs = millis();
            s_groundSlapState = GS_RUNNING;
            // Command first phase immediately: arms to -0.10
            commandArms(-GROUND_SLAP_AMP, -GROUND_SLAP_AMP);
            LOG_INFO("Stick", "%s: ground slap started", btnName);
            break;
    }
}

// ---------------------------------------------------------------------------
// Process ground slap animation (called each frame from processStickControl)
// ---------------------------------------------------------------------------
static void processGroundSlap() {
    if (s_groundSlapState != GS_RUNNING) {
        return;
    }

    unsigned long now = millis();
    if (now - s_groundSlapMs < GROUND_SLAP_HALF_MS) {
        return;  // still waiting for current phase to complete
    }

    s_groundSlapPhase++;
    s_groundSlapMs = now;

    if (s_groundSlapPhase >= GROUND_SLAP_TOTAL_PHASES) {
        // All cycles done -- return to zero
        commandArms(0.0f, 0.0f);
        s_groundSlapState = GS_IDLE;
        LOG_INFO("Stick", "Ground slap complete");
        return;
    }

    // Odd phases: +amp, Even phases: -amp
    float target;
    if (s_groundSlapPhase % 2 == 0) {
        target = -GROUND_SLAP_AMP;
    } else {
        target = GROUND_SLAP_AMP;
    }
    commandArms(target, target);
}

// ---------------------------------------------------------------------------
// Left stick motor control
// ---------------------------------------------------------------------------
// Left stick Y: velocity jog (both motors move together, preserves asymmetry)
// Left stick X: positional difference between motors (0 to PI rad)
// L3 button:    smart return to home (nearest safe front, above/below aware)
// L1 button:    cycle through home presets (Front, Up, Back, L-Front/R-Back)
// R2 trigger:   interpolate from home position to trigger target
// ---------------------------------------------------------------------------
void processStickControl() {
    const ControllerState& state = g_controllerManager.getActiveState();
    if (!state.connected) {
        return;
    }

    unsigned long now = millis();
    unsigned long elapsed = now - s_lastStickUpdateMs;
    if (elapsed < STICK_UPDATE_MS) {
        return;
    }
    s_lastStickUpdateMs = now;

    float dt = elapsed / 1000.0f;

    // Resolve motor IDs
    uint8_t leftId = resolveLeftMotorId();
    uint8_t rightId = resolveRightMotorId();
    if (leftId == 0 && rightId == 0) {
        return;
    }

    // Detect button rising edges
    uint16_t buttons = state.buttons;
    uint16_t buttonsPressed = buttons & ~s_prevButtons;
    s_prevButtons = buttons;

    // --- L3: smart return to home (nearest safe front, above/below aware) ---
    if (buttonsPressed & 0x0100) {
        float frac = fmodf(g_armBasePosition, TWO_PI);
        if (frac > PI)  { frac -= TWO_PI; }
        if (frac < -PI) { frac += TWO_PI; }

        // Arms above (frac <= 0): complete rotation forward via ceil (stays above)
        // Arms below (frac > 0):  go back via floor (stays below)
        float nearestHome;
        if (frac <= 0.0f) {
            nearestHome = ceilf(g_armBasePosition / TWO_PI) * TWO_PI;
        } else {
            nearestHome = floorf(g_armBasePosition / TWO_PI) * TWO_PI;
        }

        g_armZeroOffset += nearestHome;
        g_armBasePosition = 0.0f;
        LOG_INFO("Stick", "L3: return to home (offset=%.2f)", g_armZeroOffset);
    }

    // --- L1: cycle through home presets ---
    if (buttonsPressed & 0x0010) {
        g_armHomePresetIndex = (g_armHomePresetIndex + 1) % HOME_PRESET_COUNT;
        g_armBasePosition = 0.0f;
        g_armZeroOffset = 0.0f;
        g_trimTargetLeft = 0.0f;
        g_trimTargetRight = 0.0f;
        LOG_INFO("Stick", "L1: home -> %s", HOME_PRESETS[g_armHomePresetIndex].name);
    }

    // --- Y/B/A buttons: edge-triggered for non-Position modes ---
    if (buttonsPressed & 0x0008) {
        if (g_settingsManager.getYMode() != BTN_MODE_POSITION) {
            executeButtonAction(g_settingsManager.getYMode(),
                                0, 0, "Y");
        }
    }
    if (buttonsPressed & 0x0002) {
        if (g_settingsManager.getBMode() != BTN_MODE_POSITION) {
            executeButtonAction(g_settingsManager.getBMode(),
                                0, 0, "B");
        }
    }
    if (buttonsPressed & 0x0001) {
        if (g_settingsManager.getAMode() != BTN_MODE_POSITION) {
            executeButtonAction(g_settingsManager.getAMode(),
                                0, 0, "A");
        }
    }

    // --- Y/B/A Position mode: hold to override arm targets ---
    // Check current button state (not edge) so position is held while pressed.
    // Last checked button wins if multiple are held simultaneously.
    bool btnPosHeld = false;
    float btnPosLeft = 0.0f;
    float btnPosRight = 0.0f;

    if ((buttons & 0x0008) && g_settingsManager.getYMode() == BTN_MODE_POSITION) {
        btnPosHeld = true;
        btnPosLeft = g_settingsManager.getYLeft();
        btnPosRight = g_settingsManager.getYRight();
    }
    if ((buttons & 0x0002) && g_settingsManager.getBMode() == BTN_MODE_POSITION) {
        btnPosHeld = true;
        btnPosLeft = g_settingsManager.getBLeft();
        btnPosRight = g_settingsManager.getBRight();
    }
    if ((buttons & 0x0001) && g_settingsManager.getAMode() == BTN_MODE_POSITION) {
        btnPosHeld = true;
        btnPosLeft = g_settingsManager.getALeft();
        btnPosRight = g_settingsManager.getARight();
    }

    // --- Process ground slap animation if active ---
    processGroundSlap();

    // While ground slap is running, skip normal stick/trigger position control
    // so the slap animation isn't overwritten each frame
    if (s_groundSlapState == GS_RUNNING) {
        return;
    }

    // If a position-mode button is held, command arms directly and skip stick control
    if (btnPosHeld) {
        if (leftId > 0) {
            if (ensureMotorReady(leftId, s_trimInitLeftId, s_autoZeroedLeftId)) {
                sendMotorPosition(leftId, btnPosLeft);
            }
        }
        if (rightId > 0) {
            if (ensureMotorReady(rightId, s_trimInitRightId, s_autoZeroedRightId)) {
                sendMotorPosition(rightId, -btnPosRight);
            }
        }
        return;
    }

    // --- R2 trigger: interpolate between home and trigger target ---
    const ArmPreset& home = HOME_PRESETS[g_armHomePresetIndex];
    const ArmPreset& trig = TRIGGER_TARGETS[g_armHomePresetIndex];

    float triggerNorm = 0.0f;
    int16_t r2val = state.r2;
    if (r2val > R2_TRIGGER_DEADZONE) {
        triggerNorm = (float)(r2val - R2_TRIGGER_DEADZONE) / (1023.0f - R2_TRIGGER_DEADZONE);
        if (triggerNorm > 1.0f) { triggerNorm = 1.0f; }
    }

    float homeLeftPos  = home.leftPos  + (trig.leftPos  - home.leftPos)  * triggerNorm;
    float homeRightPos = home.rightPos + (trig.rightPos - home.rightPos) * triggerNorm;

    // Apply dead zone to stick axes
    int16_t ly = state.ly;
    int16_t lx = state.lx;
    if (abs(ly) < CONTROLLER_DEADZONE) {
        ly = 0;
    }
    if (abs(lx) < CONTROLLER_DEADZONE) {
        lx = 0;
    }

    // Accumulate base position from Y-axis jog
    if (ly != 0) {
        g_armBasePosition += (ly / 512.0f) * paramF(P_STICK_MAX_JOG) * dt;
    }

    // Compute positional difference from X-axis with deadband rescale + expo
    // Rescale lx so the range [DEADZONE..512] maps smoothly to [0..1]
    float normLx = 0.0f;
    if (lx != 0) {
        float absLx = fabsf((float)lx);
        float maxRange = 512.0f - CONTROLLER_DEADZONE;
        float rescaled = (absLx - CONTROLLER_DEADZONE) / maxRange;
        if (rescaled > 1.0f) {
            rescaled = 1.0f;
        }
        // Apply expo: blend linear and cubic for fine control near center
        float cubic = rescaled * rescaled * rescaled;
        float expoOut = (1.0f - paramF(P_DRIVE_EXPO)) * rescaled + paramF(P_DRIVE_EXPO) * cubic;
        // Restore sign
        if (lx < 0) {
            normLx = -expoOut;
        } else {
            normLx = expoOut;
        }
    }
    float difference = normLx * PI;

    // Compute final targets: preset + trigger + jog + difference + trim + offset
    float leftTarget  = homeLeftPos  + g_armBasePosition + difference / 2.0f + g_trimTargetLeft  + g_armZeroOffset;
    float rightTarget = homeRightPos + g_armBasePosition - difference / 2.0f + g_trimTargetRight + g_armZeroOffset;

    // Ensure motors are ready and send position + speed commands
    if (leftId > 0) {
        if (ensureMotorReady(leftId, s_trimInitLeftId, s_autoZeroedLeftId)) {
            sendMotorPosition(leftId, leftTarget);
        }
    }
    if (rightId > 0) {
        if (ensureMotorReady(rightId, s_trimInitRightId, s_autoZeroedRightId)) {
            sendMotorPosition(rightId, -rightTarget);
        }
    }
}

// ---------------------------------------------------------------------------
// Helper: command both arm motors to target positions (target space)
// ---------------------------------------------------------------------------
void commandArms(float leftTarget, float rightTarget) {
    uint8_t leftId = resolveLeftMotorId();
    uint8_t rightId = resolveRightMotorId();
    if (leftId > 0) {
        if (ensureMotorReady(leftId, s_trimInitLeftId, s_autoZeroedLeftId)) {
            sendMotorPosition(leftId, leftTarget);
        }
    }
    if (rightId > 0) {
        if (ensureMotorReady(rightId, s_trimInitRightId, s_autoZeroedRightId)) {
            // Right motor is negated
            sendMotorPosition(rightId, -rightTarget);
        }
    }
}

bool armGroundSlapRunning() {
    return s_groundSlapState == GS_RUNNING;
}

void armLastTargets(float* left, float* right) {
    *left = s_lastTargetLeft;
    *right = s_lastTargetRight;
}

void armResetPoseState() {
    // Same reset as self-right completion / nose-down exit
    g_armHomePresetIndex = 0;
    g_armBasePosition = 0.0f;
    g_armZeroOffset = 0.0f;
    g_trimTargetLeft = 0.0f;
    g_trimTargetRight = 0.0f;
}

void armStopMotors(const char* reason) {
    uint8_t leftId = resolveLeftMotorId();
    uint8_t rightId = resolveRightMotorId();
    if (leftId > 0) {
        g_motorManager.stopMotor(leftId, false);
    }
    if (rightId > 0) {
        g_motorManager.stopMotor(rightId, false);
    }
    // Force a full re-init (stop/clear -> PP mode -> enable) on the next command
    s_trimInitLeftId = 0;
    s_trimInitRightId = 0;
    LOG_INFO("Trim", "%s -- stopped arm motors (L=%d R=%d)", reason, leftId, rightId);
}

// ---------------------------------------------------------------------------
// Push motor tuning params to running motors if changed via the web UI
// (moved from loop())
// ---------------------------------------------------------------------------
void armPushMotorParamsIfDirty() {
    if (g_settingsManager.consumeMotorParamsDirty()) {
        float newSpd   = g_settingsManager.getMotorSpeedLimit();
        float newAccel = g_settingsManager.getMotorAcceleration();
        float newCur   = g_settingsManager.getMotorCurrentLimit();
        uint8_t leftId = resolveLeftMotorId();
        uint8_t rightId = resolveRightMotorId();
        if (leftId > 0) {
            g_motorManager.writeFloatParam(leftId, RobstrideParam::PP_SPEED, newSpd);
            g_motorManager.writeFloatParam(leftId, RobstrideParam::PP_ACCELERATION, newAccel);
            g_motorManager.writeFloatParam(leftId, RobstrideParam::LIMIT_CUR, newCur);
            g_motorManager.writeFloatParam(leftId, RobstrideParam::LIMIT_SPD, newSpd);
        }
        if (rightId > 0) {
            g_motorManager.writeFloatParam(rightId, RobstrideParam::PP_SPEED, newSpd);
            g_motorManager.writeFloatParam(rightId, RobstrideParam::PP_ACCELERATION, newAccel);
            g_motorManager.writeFloatParam(rightId, RobstrideParam::LIMIT_CUR, newCur);
            g_motorManager.writeFloatParam(rightId, RobstrideParam::LIMIT_SPD, newSpd);
        }
        LOG_INFO("Main", "Motor params pushed: spd=%.1f accel=%.1f cur=%.1f", newSpd, newAccel, newCur);
    }
}

// ---------------------------------------------------------------------------
// Periodic motor speed parameter readback (debug) (moved from loop())
// Cycles through reading PP_SPEED and LIMIT_SPD from each motor every 5s.
// Results are stored in RobstrideMotorStatus and logged.
// ---------------------------------------------------------------------------
void armPollParamReadback() {
    {
        static unsigned long s_lastSpeedReadMs = 0;
        static int s_paramReadStep = 0;
        unsigned long now2 = millis();
        if (now2 - s_lastSpeedReadMs >= 5000 && !g_motorManager.isParamReadPending()) {
            uint8_t leftId = resolveLeftMotorId();
            uint8_t rightId = resolveRightMotorId();
            bool sent = false;
            // Params to read per motor: PP_SPEED, PP_ACCEL, LIMIT_SPD, LIMIT_CUR, RUN_MODE
            static const uint16_t paramsPerMotor[] = {
                RobstrideParam::PP_SPEED,
                RobstrideParam::PP_ACCELERATION,
                RobstrideParam::LIMIT_SPD,
                RobstrideParam::LIMIT_CUR,
                RobstrideParam::RUN_MODE
            };
            static const int PARAMS_PER_MOTOR = 5;
            static const int STEP_COUNT = PARAMS_PER_MOTOR * 2;  // left + right
            for (int attempt = 0; attempt < STEP_COUNT && !sent; attempt++) {
                int step = (s_paramReadStep + attempt) % STEP_COUNT;
                uint8_t mId = (step < PARAMS_PER_MOTOR) ? leftId : rightId;
                uint16_t param = paramsPerMotor[step % PARAMS_PER_MOTOR];
                if (mId > 0) {
                    sent = g_motorManager.requestParamRead(mId, param);
                    if (sent) {
                        s_paramReadStep = (step + 1) % STEP_COUNT;
                        s_lastSpeedReadMs = now2;
                    }
                } else {
                    s_paramReadStep = (step + 1) % STEP_COUNT;
                }
            }
        }
    }
}
