// =============================================================================
// Nose-Down Balance Module - Implementation (moved from sketch.cpp)
// =============================================================================

#include "nose_down.h"
#include "config.h"
#include "debug_log.h"
#include "controller_manager.h"
#include "arm_control.h"
#include "imu.h"
#include "robot_platform.h"
#include "robot_control.h"

using namespace jrs;
using namespace jrs::robot;

// Balance controller internals for telemetry (valid while ND_BALANCING)
struct BalanceTelemetry {
    float error;
    float pidOut;
    float integral;
    float ramp;
};
static BalanceTelemetry s_balTelem = {};

// Tuning values are runtime params (main/core/robot_params.cpp); defaults are
// the config.h ND_* / SELF_RIGHT_* constants. The balance pose is
// nd.bal_l/r plus the host-adjustable offset nd.offset_l/r (default 0).
static inline float ndBalanceLeft() { return paramF(P_ND_BAL_L) + paramF(P_ND_OFFSET_L); }
static inline float ndBalanceRight() { return paramF(P_ND_BAL_R) + paramF(P_ND_OFFSET_R); }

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
void processNoseDown(bool imuTicked) {
    // Controller math (PID, arm commands, tipping confirmation) runs once per
    // 100 Hz IMU sample, as dt = IMU_UPDATE_MS and nd.confirm_count assume.
    // nd.legacy_rate = 1 restores the old every-loop-iteration behaviour.
    const bool controlTick = imuTicked || paramI(P_ND_LEGACY_RATE) != 0;

    const ControllerState& state = g_controllerManager.getActiveState();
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
    bool xPressed = (xNow && !s_prevXBtn) || robotConsumeRequest(REQ_X);  // + link ACT_BALANCE_START/STOP
    s_prevXBtn = xNow;

    switch (s_noseDownState) {
        case ND_IDLE: {
            if (xPressed) {
                if (g_isUpsideDown) {
                    // Need to self-right first before tipping
                    commandArms(paramF(P_SR_PREP_POS), paramF(P_SR_PREP_POS));
                    s_ndSrSub = NDSR_PREP;
                    s_ndSrMs = now;
                    s_noseDownState = ND_SELF_RIGHTING;
                    LOG_INFO("NoseDown", "Starting from upside-down -- self-righting first");
                } else {
                    // Already level, go straight to tipping (arms only, no drive)
                    commandArms(paramF(P_ND_TIP_L), paramF(P_ND_TIP_R));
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
                    if (now - s_ndSrMs >= (unsigned long)paramI(P_SR_PREP_MS)) {
                        commandArms(paramF(P_SR_PUSH_POS), paramF(P_SR_PUSH_POS));
                        s_ndSrMs = now;
                        s_ndSrSub = NDSR_PUSH;
                        LOG_INFO("NoseDown", "Self-right: pushing");
                    }
                    break;
                case NDSR_PUSH:
                    if (now - s_ndSrMs >= (unsigned long)paramI(P_SR_PUSH_MS)) {
                        s_ndSrSub = NDSR_DONE;
                        LOG_INFO("NoseDown", "Self-right: push done");
                    }
                    break;
                case NDSR_DONE:
                    // Now level -- transition to tipping (arms only, no drive)
                    commandArms(paramF(P_ND_TIP_L), paramF(P_ND_TIP_R));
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
                         pitchDeg, s_pitchConfirmCount, (int)paramI(P_ND_CONFIRM_COUNT), tipElapsed);
            }

            // Ignore pitch readings during settle period (arm jolt creates accel spikes)
            if (tipElapsed < (unsigned long)paramI(P_ND_SETTLE_MS)) {
                break;
            }

            // Require sustained nose-down pitch above threshold (not just a single spike)
            // (counted per IMU sample: confirm_count 10 = 100 ms)
            if (!controlTick) {
                // no new IMU sample this iteration: nothing to confirm
            } else if (pitchDeg > paramF(P_ND_ENGAGE_DEG)) {
                s_pitchConfirmCount++;
                if (s_pitchConfirmCount >= (int)paramI(P_ND_CONFIRM_COUNT)) {
                    // Confirmed! Start PID balance (arms only, no drive)
                    s_balanceStartMs = now;
                    s_lastRampMs = now;
                    s_rampProgress = 0.0f;
                    s_pidIntegral = 0.0f;
                    s_pidPrevError = 0.0f;
                    s_noseDownState = ND_BALANCING;
                    LOG_INFO("NoseDown", "Pitch %.1f deg confirmed -- PID engaged, ramping arms slowly", pitchDeg);
                    recordEvent(telemetry::EV_BALANCE_ENGAGED, imuPitchAngle());
                }
            } else {
                // Reset counter if pitch drops below threshold
                s_pitchConfirmCount = 0;
            }

            if (tipElapsed >= (unsigned long)paramI(P_ND_TIP_TIMEOUT_MS)) {
                // Timeout -- couldn't reach balance, abort
                commandArms(0.0f, 0.0f);
                g_armHomePresetIndex = 0;
                g_armBasePosition = 0.0f;
                g_armZeroOffset = 0.0f;
                s_noseDownState = ND_IDLE;
                LOG_INFO("NoseDown", "Timeout -- aborting, pitch was %.1f deg", pitchDeg);
                recordEvent(telemetry::EV_TIP_TIMEOUT, imuPitchAngle());
            }
            break;
        }

        case ND_BALANCING: {
            // Check if we fell out of balance -- re-enter tipping
            // Use negative pitch: nose-down is negative, so -pitchAngle is positive when nose-down
            {
                float noseDownDeg = -imuPitchAngle() * (180.0f / PI);  // positive when nose is down
                if (noseDownDeg < paramF(P_ND_LOST_DEG)) {
                    LOG_INFO("NoseDown", "Lost balance (noseDown=%.1f deg) -- re-entering tipping", noseDownDeg);
                    recordEvent(telemetry::EV_BALANCE_LOST, imuPitchAngle());
                    commandArms(paramF(P_ND_TIP_L), paramF(P_ND_TIP_R));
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
                s_exitStartLeft  = paramF(P_ND_TIP_L)  + (ndBalanceLeft()  - paramF(P_ND_TIP_L))  * s_rampProgress;
                s_exitStartRight = paramF(P_ND_TIP_R) + (ndBalanceRight() - paramF(P_ND_TIP_R)) * s_rampProgress;

                s_noseDownMs = now;
                s_noseDownState = ND_EXITING;
                s_pidIntegral = 0.0f;
                s_pidPrevError = 0.0f;
                LOG_INFO("NoseDown", "Exiting -- sweeping arms to Front (ramp was %.0f%%)", s_rampProgress * 100.0f);
                break;
            }

            // Ramp + PID + arm command once per IMU sample
            if (!controlTick) {
                break;
            }

            // Pitch-gated ramp: only advance when pitch error is small
            {
                float errorDeg = fabsf(paramF(P_ND_SETPOINT_RAD) - imuPitchAngle()) * (180.0f / PI);
                float rampDt = (float)(now - s_lastRampMs) / (float)paramI(P_ND_RAMP_MS);
                s_lastRampMs = now;
                if (errorDeg < paramF(P_ND_RAMP_GATE_DEG)) {
                    // Pitch is close to setpoint -- advance ramp
                    s_rampProgress += rampDt;
                    if (s_rampProgress > 1.0f) { s_rampProgress = 1.0f; }
                }
                // else: pitch error too large, freeze ramp and let PID stabilize
            }
            float nominalLeft  = paramF(P_ND_TIP_L)  + (ndBalanceLeft()  - paramF(P_ND_TIP_L))  * s_rampProgress;
            float nominalRight = paramF(P_ND_TIP_R) + (ndBalanceRight() - paramF(P_ND_TIP_R)) * s_rampProgress;

            // Compute world-frame angles from vertical for gain scheduling
            float phiL = -(nominalLeft + PI);
            float phiR = -(nominalRight + PI);
            float sensL = -cosf(phiL);
            float sensR = -cosf(phiR);
            float totalSens = sensL + sensR;

            // PID error
            float error = paramF(P_ND_SETPOINT_RAD) - imuPitchAngle();
            float dt = IMU_UPDATE_MS / 1000.0f;

            // Integral with anti-windup
            s_pidIntegral += error * dt;
            if (s_pidIntegral > paramF(P_ND_I_LIMIT)) {
                s_pidIntegral = paramF(P_ND_I_LIMIT);
            }
            if (s_pidIntegral < -paramF(P_ND_I_LIMIT)) {
                s_pidIntegral = -paramF(P_ND_I_LIMIT);
            }

            // Derivative from gyro pitch rate (cleaner than differentiating accel)
            float derivative = -imuGyroPitchRate();

            // PID output
            float pidOut = paramF(P_ND_KP) * error + paramF(P_ND_KI) * s_pidIntegral + paramF(P_ND_KD) * derivative;
            if (pidOut > paramF(P_ND_OUT_LIMIT)) { pidOut = paramF(P_ND_OUT_LIMIT); }
            if (pidOut < -paramF(P_ND_OUT_LIMIT)) { pidOut = -paramF(P_ND_OUT_LIMIT); }

            s_pidPrevError = error;

            // Gain-scheduled offset distribution
            float leftTarget = nominalLeft;
            float rightTarget = nominalRight;

            if (fabsf(totalSens) > paramF(P_ND_MIN_SENS)) {
                // Uniform mode: both arms move same direction, scaled by total sensitivity
                float offset = pidOut / totalSens;
                // Hard clamp to prevent arm position explosions near low-sensitivity zones
                if (offset > paramF(P_ND_MAX_ARM_OFFSET)) { offset = paramF(P_ND_MAX_ARM_OFFSET); }
                if (offset < -paramF(P_ND_MAX_ARM_OFFSET)) { offset = -paramF(P_ND_MAX_ARM_OFFSET); }
                leftTarget  = nominalLeft  + offset;
                rightTarget = nominalRight + offset;
            } else {
                // Differential mode: arms on opposite sides of zero-crossing
                float diffSens = sensL - sensR;
                if (fabsf(diffSens) > paramF(P_ND_MIN_SENS)) {
                    float diffOffset = pidOut / diffSens;
                    // Hard clamp to prevent arm position explosions
                    if (diffOffset > paramF(P_ND_MAX_ARM_OFFSET)) { diffOffset = paramF(P_ND_MAX_ARM_OFFSET); }
                    if (diffOffset < -paramF(P_ND_MAX_ARM_OFFSET)) { diffOffset = -paramF(P_ND_MAX_ARM_OFFSET); }
                    leftTarget  = nominalLeft  + diffOffset;
                    rightTarget = nominalRight - diffOffset;
                }
                // else: both sensitivities near zero, just follow ramp
            }

            commandArms(leftTarget, rightTarget);

            s_balTelem.error = error;
            s_balTelem.pidOut = pidOut;
            s_balTelem.integral = s_pidIntegral;
            s_balTelem.ramp = s_rampProgress;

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

            // Arm sweep over nd.exit_ms (no drive, arms only)
            float progress = (float)elapsed / (float)paramI(P_ND_EXIT_MS);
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

bool noseDownBalanceTelemetry(float* error, float* pidOut, float* integral, float* ramp) {
    if (s_noseDownState != ND_BALANCING) {
        return false;
    }
    *error = s_balTelem.error;
    *pidOut = s_balTelem.pidOut;
    *integral = s_balTelem.integral;
    *ramp = s_balTelem.ramp;
    return true;
}
