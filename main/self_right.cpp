// =============================================================================
// Self-Right Module - Implementation (moved from sketch.cpp)
// =============================================================================

#include "self_right.h"
#include "config.h"
#include "debug_log.h"
#include "controller_manager.h"
#include "arm_control.h"
#include "robot_platform.h"
#include "robot_control.h"

using namespace jrs::robot;

// ---------------------------------------------------------------------------
// Self-righting state machine (Select button)
// ---------------------------------------------------------------------------
static SelfRightState s_selfRightState = SR_IDLE;
static unsigned long s_selfRightMs = 0;       // Timestamp for state transitions
static bool s_prevSelectBtn = false;          // Edge detection for Select button

// ---------------------------------------------------------------------------
// Self-righting state machine (Select button)
// ---------------------------------------------------------------------------
void processSelfRight() {
    const ControllerState& state = g_controllerManager.getActiveState();
    if (!state.connected) {
        // If controller lost during self-right, abort
        if (s_selfRightState != SR_IDLE) {
            s_selfRightState = SR_IDLE;
            LOG_INFO("SelfRight", "Aborted -- controller lost");
        }
        return;
    }

    unsigned long now = millis();

    // Edge detection for Select button (miscButtons bit 1)
    bool selectNow = (state.miscButtons & 0x02) != 0;
    bool selectPressed = (selectNow && !s_prevSelectBtn) || robotConsumeRequest(REQ_SELECT);  // + link ACT_SELF_RIGHT
    s_prevSelectBtn = selectNow;

    switch (s_selfRightState) {
        case SR_IDLE:
            if (selectPressed) {
                // Command arms to prep position ("Up" -- touches ground when inverted)
                commandArms(paramF(P_SR_PREP_POS), paramF(P_SR_PREP_POS));
                s_selfRightMs = now;
                s_selfRightState = SR_PREP;
                LOG_INFO("SelfRight", "Starting -- arms to prep (%.2f)", paramF(P_SR_PREP_POS));
            }
            break;

        case SR_PREP:
            if (now - s_selfRightMs >= (unsigned long)paramI(P_SR_PREP_MS)) {
                // Arms are in position, now push + drive forward
                commandArms(paramF(P_SR_PUSH_POS), paramF(P_SR_PUSH_POS));
                s_selfRightMs = now;
                s_selfRightState = SR_PUSH;
                LOG_INFO("SelfRight", "Pushing -- arms to %.2f (arms only)",
                         paramF(P_SR_PUSH_POS));
            }
            break;

        case SR_PUSH:
            if (now - s_selfRightMs >= (unsigned long)paramI(P_SR_PUSH_MS)) {
                s_selfRightState = SR_DONE;
                LOG_INFO("SelfRight", "Push complete, resetting");
            }
            break;

        case SR_DONE:
            // Reset arm state and return to Front
            g_armHomePresetIndex = 0;
            g_armBasePosition = 0.0f;
            g_armZeroOffset = 0.0f;
            g_trimTargetLeft = 0.0f;
            g_trimTargetRight = 0.0f;
            commandArms(0.0f, 0.0f);
            s_selfRightState = SR_IDLE;
            LOG_INFO("SelfRight", "Done -- arms to Front, back to idle");
            break;
    }
}

SelfRightState selfRightState() {
    return s_selfRightState;
}
