// =============================================================================
// Nose-Down Balance Module - Implementation (moved from sketch.cpp)
// =============================================================================

#include "nose_down.h"
#include "config.h"
#include "debug_log.h"
#include "controller_manager.h"
#include "arm_control.h"
#include "imu.h"

// ---------------------------------------------------------------------------
// Nose-down balance state machine (X button)
// ---------------------------------------------------------------------------
static NoseDownState s_noseDownState = ND_IDLE;
static unsigned long s_noseDownMs = 0;        // Timestamp for state transitions
static unsigned long s_balanceStartMs = 0;    // When PID balancing began
static float s_rampProgress = 0.0f;          // Pitch-gated ramp [0..1] (replaces time-based ramp)
static unsigned long s_lastRampMs = 0;       // Last time we advanced the ramp
static bool s_prevXBtn = false;               // Edge detection for X button

// PID state for nose-down balance
static float s_pidIntegral = 0.0f;
static float s_pidPrevError = 0.0f;

// Nose-down self-righting sub-state (reuses SR logic)
enum NdSelfRightSub { NDSR_PREP, NDSR_PUSH, NDSR_DONE };
static NdSelfRightSub s_ndSrSub = NDSR_PREP;
static unsigned long s_ndSrMs = 0;

// Arm positions captured at nose-down exit start
static float s_exitStartLeft = 0.0f;
static float s_exitStartRight = 0.0f;

// Pitch confirmation counter for tipping -> balancing transition
static int s_pitchConfirmCount = 0;

// ---------------------------------------------------------------------------
// Nose-down PID balance state machine (X button)
// ---------------------------------------------------------------------------
void processNoseDown() {
    const ControllerState& state = g_controllerManager.getState(0);
    if (!state.connected) {
        // If controller lost during nose-down, abort
        if (s_noseDownState != ND_IDLE) {
            s_noseDownState = ND_IDLE;
            s_pidIntegral = 0.0f;
            s_pidPrevError = 0.0f;
            LOG_INFO("NoseDown", "Aborted -- controller lost");
        }
        return;
    }

    unsigned long now = millis();

    // Edge detection for X button (buttons bit 2 = 0x0004)
    bool xNow = (state.buttons & 0x0004) != 0;
    bool xPressed = xNow && !s_prevXBtn;
    s_prevXBtn = xNow;

    switch (s_noseDownState) {
        case ND_IDLE: {
            if (xPressed) {
                if (g_isUpsideDown) {
                    // Need to self-right first before tipping
                    commandArms(SELF_RIGHT_PREP_POS, SELF_RIGHT_PREP_POS);
                    s_ndSrSub = NDSR_PREP;
                    s_ndSrMs = now;
                    s_noseDownState = ND_SELF_RIGHTING;
                    LOG_INFO("NoseDown", "Starting from upside-down -- self-righting first");
                } else {
                    // Already level, go straight to tipping (arms only, no drive)
                    commandArms(ND_TIP_LEFT, ND_TIP_RIGHT);
                    s_noseDownMs = now;
                    s_pitchConfirmCount = 0;
                    s_noseDownState = ND_TIPPING;
                    LOG_INFO("NoseDown", "Starting -- tipping forward (arms only)");
                }
            }
            break;
        }

        case ND_SELF_RIGHTING: {
            // Reuse self-right arm sweep logic as a sub-state
            switch (s_ndSrSub) {
                case NDSR_PREP:
                    if (now - s_ndSrMs >= SELF_RIGHT_PREP_MS) {
                        commandArms(SELF_RIGHT_PUSH_POS, SELF_RIGHT_PUSH_POS);
                        s_ndSrMs = now;
                        s_ndSrSub = NDSR_PUSH;
                        LOG_INFO("NoseDown", "Self-right: pushing");
                    }
                    break;
                case NDSR_PUSH:
                    if (now - s_ndSrMs >= SELF_RIGHT_PUSH_MS) {
                        s_ndSrSub = NDSR_DONE;
                        LOG_INFO("NoseDown", "Self-right: push done");
                    }
                    break;
                case NDSR_DONE:
                    // Now level -- transition to tipping (arms only, no drive)
                    commandArms(ND_TIP_LEFT, ND_TIP_RIGHT);
                    s_noseDownMs = now;
                    s_pitchConfirmCount = 0;
                    s_noseDownState = ND_TIPPING;
                    LOG_INFO("NoseDown", "Self-right complete -- now tipping forward (arms only)");
                    break;
            }
            break;
        }

        case ND_TIPPING: {
            unsigned long tipElapsed = now - s_noseDownMs;
            // Use negative pitch (nose-down only), not fabsf which would accept upside-down
            float pitchDeg = -imuPitchAngle() * (180.0f / PI);  // positive when nose is down

            // Periodic logging during tipping (every 500ms)
            static unsigned long s_lastTipLogMs = 0;
            if (now - s_lastTipLogMs >= 500) {
                s_lastTipLogMs = now;
                LOG_INFO("NoseDown", "Tipping: pitch=%.1f deg, confirm=%d/%d, elapsed=%lu ms",
                         pitchDeg, s_pitchConfirmCount, ND_PITCH_CONFIRM_COUNT, tipElapsed);
            }

            // Ignore pitch readings during settle period (arm jolt creates accel spikes)
            if (tipElapsed < ND_TIP_SETTLE_MS) {
                break;
            }

            // Require sustained nose-down pitch above threshold (not just a single spike)
            if (pitchDeg > ND_PITCH_ENGAGED_DEG) {
                s_pitchConfirmCount++;
                if (s_pitchConfirmCount >= ND_PITCH_CONFIRM_COUNT) {
                    // Confirmed! Start PID balance (arms only, no drive)
                    s_balanceStartMs = now;
                    s_lastRampMs = now;
                    s_rampProgress = 0.0f;
                    s_pidIntegral = 0.0f;
                    s_pidPrevError = 0.0f;
                    s_noseDownState = ND_BALANCING;
                    LOG_INFO("NoseDown", "Pitch %.1f deg confirmed -- PID engaged, ramping arms slowly", pitchDeg);
                }
            } else {
                // Reset counter if pitch drops below threshold
                s_pitchConfirmCount = 0;
            }

            if (tipElapsed >= ND_TIP_TIMEOUT_MS) {
                // Timeout -- couldn't reach balance, abort
                commandArms(0.0f, 0.0f);
                g_armHomePresetIndex = 0;
                g_armBasePosition = 0.0f;
                g_armZeroOffset = 0.0f;
                s_noseDownState = ND_IDLE;
                LOG_INFO("NoseDown", "Timeout -- aborting, pitch was %.1f deg", pitchDeg);
            }
            break;
        }

        case ND_BALANCING: {
            // Check if we fell out of balance -- re-enter tipping
            // Use negative pitch: nose-down is negative, so -pitchAngle is positive when nose-down
            {
                float noseDownDeg = -imuPitchAngle() * (180.0f / PI);  // positive when nose is down
                if (noseDownDeg < ND_PITCH_LOST_DEG) {
                    LOG_INFO("NoseDown", "Lost balance (noseDown=%.1f deg) -- re-entering tipping", noseDownDeg);
                    commandArms(ND_TIP_LEFT, ND_TIP_RIGHT);
                    s_noseDownMs = now;
                    s_pitchConfirmCount = 0;
                    s_rampProgress = 0.0f;
                    s_pidIntegral = 0.0f;
                    s_pidPrevError = 0.0f;
                    s_noseDownState = ND_TIPPING;
                    break;
                }
            }

            // Check for X press to exit
            if (xPressed) {
                // Capture current arm positions for smooth exit ramp
                s_exitStartLeft  = ND_TIP_LEFT  + (ND_BALANCE_LEFT  - ND_TIP_LEFT)  * s_rampProgress;
                s_exitStartRight = ND_TIP_RIGHT + (ND_BALANCE_RIGHT - ND_TIP_RIGHT) * s_rampProgress;

                s_noseDownMs = now;
                s_noseDownState = ND_EXITING;
                s_pidIntegral = 0.0f;
                s_pidPrevError = 0.0f;
                LOG_INFO("NoseDown", "Exiting -- sweeping arms to Front (ramp was %.0f%%)", s_rampProgress * 100.0f);
                break;
            }

            // Pitch-gated ramp: only advance when pitch error is small
            {
                float errorDeg = fabsf(ND_PITCH_SETPOINT - imuPitchAngle()) * (180.0f / PI);
                float rampDt = (float)(now - s_lastRampMs) / (float)ND_ARM_RAMP_MS;
                s_lastRampMs = now;
                if (errorDeg < ND_RAMP_ERROR_GATE_DEG) {
                    // Pitch is close to setpoint -- advance ramp
                    s_rampProgress += rampDt;
                    if (s_rampProgress > 1.0f) { s_rampProgress = 1.0f; }
                }
                // else: pitch error too large, freeze ramp and let PID stabilize
            }
            float nominalLeft  = ND_TIP_LEFT  + (ND_BALANCE_LEFT  - ND_TIP_LEFT)  * s_rampProgress;
            float nominalRight = ND_TIP_RIGHT + (ND_BALANCE_RIGHT - ND_TIP_RIGHT) * s_rampProgress;

            // Compute world-frame angles from vertical for gain scheduling
            float phiL = -(nominalLeft + PI);
            float phiR = -(nominalRight + PI);
            float sensL = -cosf(phiL);
            float sensR = -cosf(phiR);
            float totalSens = sensL + sensR;

            // PID error
            float error = ND_PITCH_SETPOINT - imuPitchAngle();
            float dt = IMU_UPDATE_MS / 1000.0f;

            // Integral with anti-windup
            s_pidIntegral += error * dt;
            if (s_pidIntegral > ND_PID_INTEGRAL_LIMIT) {
                s_pidIntegral = ND_PID_INTEGRAL_LIMIT;
            }
            if (s_pidIntegral < -ND_PID_INTEGRAL_LIMIT) {
                s_pidIntegral = -ND_PID_INTEGRAL_LIMIT;
            }

            // Derivative from gyro pitch rate (cleaner than differentiating accel)
            float derivative = -imuGyroPitchRate();

            // PID output
            float pidOut = ND_PID_KP * error + ND_PID_KI * s_pidIntegral + ND_PID_KD * derivative;
            if (pidOut > ND_PID_OUTPUT_LIMIT) { pidOut = ND_PID_OUTPUT_LIMIT; }
            if (pidOut < -ND_PID_OUTPUT_LIMIT) { pidOut = -ND_PID_OUTPUT_LIMIT; }

            s_pidPrevError = error;

            // Gain-scheduled offset distribution
            float leftTarget = nominalLeft;
            float rightTarget = nominalRight;

            if (fabsf(totalSens) > ND_MIN_SENSITIVITY) {
                // Uniform mode: both arms move same direction, scaled by total sensitivity
                float offset = pidOut / totalSens;
                // Hard clamp to prevent arm position explosions near low-sensitivity zones
                if (offset > ND_MAX_ARM_OFFSET) { offset = ND_MAX_ARM_OFFSET; }
                if (offset < -ND_MAX_ARM_OFFSET) { offset = -ND_MAX_ARM_OFFSET; }
                leftTarget  = nominalLeft  + offset;
                rightTarget = nominalRight + offset;
            } else {
                // Differential mode: arms on opposite sides of zero-crossing
                float diffSens = sensL - sensR;
                if (fabsf(diffSens) > ND_MIN_SENSITIVITY) {
                    float diffOffset = pidOut / diffSens;
                    // Hard clamp to prevent arm position explosions
                    if (diffOffset > ND_MAX_ARM_OFFSET) { diffOffset = ND_MAX_ARM_OFFSET; }
                    if (diffOffset < -ND_MAX_ARM_OFFSET) { diffOffset = -ND_MAX_ARM_OFFSET; }
                    leftTarget  = nominalLeft  + diffOffset;
                    rightTarget = nominalRight - diffOffset;
                }
                // else: both sensitivities near zero, just follow ramp
            }

            commandArms(leftTarget, rightTarget);

            // Periodic PID telemetry (every 250ms)
            static unsigned long s_lastBalLogMs = 0;
            if (now - s_lastBalLogMs >= 250) {
                s_lastBalLogMs = now;
                float pitchDeg = imuPitchAngle() * (180.0f / PI);
                LOG_INFO("NoseDown", "BAL: pitch=%.1f err=%.2f pid=%.2f ramp=%.0f%% nomL=%.2f nomR=%.2f armL=%.2f armR=%.2f sens=%.2f",
                         pitchDeg, error, pidOut, s_rampProgress * 100.0f,
                         nominalLeft, nominalRight, leftTarget, rightTarget, totalSens);
            }
            break;
        }

        case ND_EXITING: {
            unsigned long elapsed = now - s_noseDownMs;

            // Arm sweep over ND_EXIT_MS (no drive, arms only)
            float progress = (float)elapsed / (float)ND_EXIT_MS;
            if (progress > 1.0f) { progress = 1.0f; }

            // Sweep arms from exit start position through "Up" to "Front"
            // First half: move to "Up" (-1.79, -1.79)
            // Second half: move from "Up" to "Front" (0.0, 0.0)
            float leftTarget, rightTarget;
            if (progress < 0.5f) {
                float subT = progress * 2.0f; // 0..1 for first half
                leftTarget  = s_exitStartLeft  + (-1.79f - s_exitStartLeft)  * subT;
                rightTarget = s_exitStartRight + (-1.79f - s_exitStartRight) * subT;
            } else {
                float subT = (progress - 0.5f) * 2.0f; // 0..1 for second half
                leftTarget  = -1.79f + (0.0f - (-1.79f)) * subT;
                rightTarget = -1.79f + (0.0f - (-1.79f)) * subT;
            }
            commandArms(leftTarget, rightTarget);

            if (progress >= 1.0f) {
                // Exit complete
                g_armHomePresetIndex = 0;
                g_armBasePosition = 0.0f;
                g_armZeroOffset = 0.0f;
                g_trimTargetLeft = 0.0f;
                g_trimTargetRight = 0.0f;
                commandArms(0.0f, 0.0f);
                s_noseDownState = ND_IDLE;
                LOG_INFO("NoseDown", "Exit complete -- back to idle");
            }
            break;
        }
    }
}

NoseDownState noseDownState() {
    return s_noseDownState;
}
