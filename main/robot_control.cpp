// =============================================================================
// Robot Control Module - Implementation
// =============================================================================

#include "robot_control.h"
#include "config.h"
#include "debug_log.h"
#include "controller_manager.h"
#include "drive_manager.h"
#include "motor_manager.h"
#include "wifi_manager.h"
#include "imu.h"
#include "arm_control.h"
#include "self_right.h"
#include "nose_down.h"
#include "loop_stats.h"
#include "robot_platform.h"
#include "robot_input.h"
#include "robot_util.h"

#include <esp_system.h>
#include <math.h>

using namespace jrs;
using namespace jrs::robot;

static const char* TAG = "Robot";

extern DriveManager g_driveManager;
extern MotorManager g_motorManager;
extern WiFiManager g_wifiManager;

// Ring sizes: ~60 s of 100 Hz samples and 256 events in PSRAM. The internal
// fallbacks only keep the link working if PSRAM is unavailable.
static const uint32_t TELEM_RING_SAMPLES = 6000;
static const uint32_t TELEM_RING_FALLBACK = 32;
static const uint32_t EVENT_RING_ENTRIES = 256;
static const uint32_t EVENT_RING_FALLBACK = 16;

TelemetryRing g_telemetry;
EventRing g_events;
ControlArbiter g_arbiter;
volatile bool g_otaActive = false;
volatile bool g_linkClientConnected = false;

static PortMuxLock s_telemLock;
static PortMuxLock s_eventLock;

// ---- Loop-owned state ------------------------------------------------------
static volatile uint8_t s_mode = telemetry::MODE_IDLE;
static uint32_t s_requests = 0;
static bool s_inputLostPulse = false;
static SlackHold s_hold;  // arms stay slack until new arm input (robot_input.h)
static volatile bool s_motionIdle = false;
static bool s_wasEstop = false;
static bool s_wasOta = false;
static uint32_t s_leaseEpoch = 0;
static bool s_gamepadWasConnected[CONTROLLER_MAX_COUNT] = {};
static bool s_wifiWasConnected = false;
static uint8_t s_prevFaultL = 0;
static uint8_t s_prevFaultR = 0;

struct ArmOverride {
    bool active;
    float left;
    float right;
    unsigned long lastSendMs;
};
static ArmOverride s_armOverride = {};

// ---------------------------------------------------------------------------
// Setup / events
// ---------------------------------------------------------------------------

void robotControlBegin() {
    size_t got = 0;
    void* tp = psramAlloc(TELEM_RING_SAMPLES * sizeof(Sample), TELEM_RING_FALLBACK * sizeof(Sample), &got,
                          "telemetry ring");
    g_telemetry.init((Sample*)tp, tp ? (uint32_t)(got / sizeof(Sample)) : 0, &s_telemLock);

    void* ep = psramAlloc(EVENT_RING_ENTRIES * sizeof(EventEntry), EVENT_RING_FALLBACK * sizeof(EventEntry), &got,
                          "event ring");
    g_events.init((EventEntry*)ep, ep ? (uint32_t)(got / sizeof(EventEntry)) : 0, &s_eventLock);

    g_arbiter.setEventRing(&g_events);

    LOG_INFO(TAG, "Telemetry ring %lu samples (%lu s), event ring %lu",
             (unsigned long)g_telemetry.capacity(),
             (unsigned long)(g_telemetry.capacity() / telemetry::SAMPLE_RATE_HZ),
             (unsigned long)g_events.capacity());

    recordEvent(telemetry::EV_BOOT, (float)esp_reset_reason());
}

void recordEvent(uint16_t code, float a, float b, const char* text) {
    g_events.record(code, a, b, (uint32_t)millis(), text);
}

// ---------------------------------------------------------------------------
// Overrides and lease bookkeeping
// ---------------------------------------------------------------------------

static void clearLinkOverrides() {
    g_controllerManager.clearLinkInput();
    s_armOverride.active = false;
    g_driveManager.clearOverride();
}

// A new lease starts with a neutral virtual gamepad and no overrides.
static void syncLeaseEpoch() {
    uint32_t epoch = g_arbiter.leaseEpoch();
    if (epoch != s_leaseEpoch) {
        s_leaseEpoch = epoch;
        clearLinkOverrides();
        LOG_INFO(TAG, "Link control lease taken (source %u)", g_arbiter.owner());
    }
}

static void releaseSlackHold(const char* why) {
    if (s_hold.held()) {
        s_hold.release();
        LOG_INFO(TAG, "Arms enabled again (%s)", why);
    }
}

static void engageSlackHold(const char* why) {
    if (!s_hold.held()) {
        LOG_INFO(TAG, "Arms held slack until new arm input (%s)", why);
    }
    s_hold.engage();
}

bool armsCommandAllowed() {
    return !s_hold.held() && !g_arbiter.estopped() && !g_otaActive;
}

bool robotArmOverrideActive() {
    return s_armOverride.active;
}

void robotApplyArmOverride() {
    unsigned long now = millis();
    if (now - s_armOverride.lastSendMs < STICK_UPDATE_MS) {
        return;
    }
    s_armOverride.lastSendMs = now;
    commandArms(s_armOverride.left, s_armOverride.right);
}

// ---------------------------------------------------------------------------
// Per-loop update
// ---------------------------------------------------------------------------

void robotControlPreUpdate() {
    uint32_t now = (uint32_t)millis();

    // Lease expiry and "a human always wins"
    g_arbiter.tick(now, (uint32_t)paramI(P_LINK_LEASE_MS));
    g_arbiter.humanInput(now, g_controllerManager.physicalNewPress(), g_controllerManager.physicalActive());
    syncLeaseEpoch();
    uint8_t leaseEnd = g_arbiter.consumeLeaseEnd();
    if (leaseEnd == LEASE_END_HUMAN) {
        // Human takeover: the revoking press must not act as well, a running
        // state machine keeps running (now under the gamepad), and arms that
        // followed an ARM_TARGET override do not jump to the stale stick pose.
        g_controllerManager.swallowHeldButtons();
        if (s_armOverride.active) {
            engageSlackHold("takeover ended ARM_TARGET");
        }
        clearLinkOverrides();
        LOG_INFO(TAG, "Link lease revoked: gamepad button pressed");
    } else if (leaseEnd != LEASE_END_NONE) {
        clearLinkOverrides();
        LOG_INFO(TAG, "Link lease ended (reason %u)", leaseEnd);
    }
    if (g_arbiter.consumeInputLost()) {
        // Same as a gamepad disconnect: state machines abort, arms go slack
        // and stay slack until the next arm input.
        s_inputLostPulse = true;
        engageSlackHold("lease lost");
    }

    // E-stop: every latch is applied (even one cleared before this loop ran).
    bool estop = g_arbiter.estopped();
    if (g_arbiter.consumeEstopLatched()) {
        clearLinkOverrides();
        armStopMotors("E-stop");
        g_driveManager.forceNeutralFor(100);  // also if already cleared again
        s_inputLostPulse = true;              // state machines abort
        engageSlackHold("e-stop");            // motors re-init on new arm input after clear
        LOG_WARN(TAG, "E-STOP latched");
    }
    if (!estop && s_wasEstop) {
        LOG_INFO(TAG, "E-stop cleared");
    }
    s_wasEstop = estop;

    // OTA session (robotPrepareForOta() already stopped everything)
    bool ota = g_otaActive;
    if (ota && !s_wasOta) {
        clearLinkOverrides();
        armStopMotors("OTA");
    } else if (!ota && s_wasOta) {
        engageSlackHold("OTA ended");
    }
    s_wasOta = ota;

    // Wheels exactly neutral (no smoothing) while e-stopped or updating
    g_driveManager.setForceNeutral(estop || ota);

    // Physical gamepad connect / disconnect events
    for (int i = 0; i < CONTROLLER_MAX_COUNT; i++) {
        bool c = g_controllerManager.getState(i).connected;
        if (c != s_gamepadWasConnected[i]) {
            recordEvent(c ? telemetry::EV_GAMEPAD_CONNECT : telemetry::EV_GAMEPAD_DISCONNECT, (float)i);
            s_gamepadWasConnected[i] = c;
        }
    }

    // WiFi events
    bool wifi = g_wifiManager.isConnected();
    if (wifi != s_wifiWasConnected) {
        if (wifi) {
            recordEvent(telemetry::EV_WIFI_CONNECT, (float)g_wifiManager.getRSSI());
        } else {
            recordEvent(telemetry::EV_WIFI_DISCONNECT);
        }
        s_wifiWasConnected = wifi;
    }

    // Active input for this iteration
    bool blocked = estop || ota || s_inputLostPulse;
    g_controllerManager.selectActive(g_arbiter.leaseHeld(), blocked);
    s_inputLostPulse = false;

    // Slack hold: released only by a neutral -> active transition of arm input
    const ControllerState& active = g_controllerManager.getActiveState();
    InputBits bits = {active.buttons, active.miscButtons, active.dpad};
    bool intent = armIntent(bits, active.lx, active.ly, active.r2, R2_TRIGGER_DEADZONE);
    if (s_hold.update(active.connected, (uint8_t)g_controllerManager.getActiveSource(), intent)) {
        LOG_INFO(TAG, "Arms enabled again (arm input)");
    }
}

static const RobstrideMotorStatus* statusForId(uint8_t id) {
    if (id == 0) {
        return nullptr;
    }
    for (int i = 0; i < g_motorManager.getMotorCount(); i++) {
        if (g_motorManager.getMotorId(i) == id) {
            return &g_motorManager.getMotorStatus(i);
        }
    }
    return nullptr;
}

static int8_t clampTemp(float t) {
    if (t > 127.0f) { return 127; }
    if (t < -128.0f) { return -128; }
    return (int8_t)lroundf(t);
}

static void recordSample() {
    const ImuRaw& raw = imuRaw();
    const ControllerState& in = g_controllerManager.getActiveState();
    uint8_t leftId = resolveLeftMotorId();
    uint8_t rightId = resolveRightMotorId();
    const RobstrideMotorStatus* ls = statusForId(leftId);
    const RobstrideMotorStatus* rs = statusForId(rightId);

    Sample s;
    memset(&s, 0, sizeof(s));
    s.t_ms = raw.sampleMs;
    s.loop_max_us = loopStatsTakeMaxSinceSample();
    s.ctrl_dt_us = (uint16_t)(raw.dtUs > 65535u ? 65535u : raw.dtUs);

    uint16_t flags = 0;
    if (g_isUpsideDown) { flags |= telemetry::FLAG_UPSIDE_DOWN; }
    if (g_controllerManager.getConnectedCount() > 0) { flags |= telemetry::FLAG_GAMEPAD_CONNECTED; }
    if (g_linkClientConnected) { flags |= telemetry::FLAG_LINK_CONNECTED; }
    if (g_arbiter.leaseHeld()) { flags |= telemetry::FLAG_LINK_CONTROL; }
    if (g_arbiter.estopped()) { flags |= telemetry::FLAG_ESTOP; }
    if (ls && ls->stale) { flags |= telemetry::FLAG_ARM_L_STALE; }
    if (rs && rs->stale) { flags |= telemetry::FLAG_ARM_R_STALE; }
    if (ls && ls->enabled) { flags |= telemetry::FLAG_ARM_L_ENABLED; }
    if (rs && rs->enabled) { flags |= telemetry::FLAG_ARM_R_ENABLED; }
    if (g_wifiManager.isConnected()) { flags |= telemetry::FLAG_WIFI_CONNECTED; }
    if (g_motorManager.isRunning()) { flags |= telemetry::FLAG_CAN_OK; }
    if (g_otaActive) { flags |= telemetry::FLAG_OTA_ACTIVE; }
    if (g_driveManager.isOverrideActive()) { flags |= telemetry::FLAG_DRIVE_OVERRIDE; }
    s.flags = flags;
    s.mode = s_mode;
    s.input = robotInputSource();
    s.arm_l_fault = ls ? ls->errorCode : 0;
    s.arm_r_fault = rs ? rs->errorCode : 0;

    s.pitch_rad = imuPitchAngle();
    s.pitch_rate_rad_s = imuGyroPitchRate();
    s.accel_x_g = raw.accelX;
    s.accel_y_g = raw.accelY;
    s.accel_z_g = raw.accelZ;
    s.gyro_x_dps = raw.gyroX;
    s.gyro_y_dps = raw.gyroY;
    s.gyro_z_dps = raw.gyroZ;

    float err = 0.0f, out = 0.0f, integ = 0.0f, ramp = 0.0f;
    if (noseDownBalanceTelemetry(&err, &out, &integ, &ramp)) {
        s.bal_err_rad = err;
        s.bal_out_rad = out;
        s.bal_i = integ;
        s.bal_ramp = ramp;
    }

    // Target space: right arm negated
    armLastTargets(&s.arm_l_tgt_rad, &s.arm_r_tgt_rad);
    if (ls) {
        s.arm_l_pos_rad = ls->position;
        s.arm_l_vel_rad_s = ls->velocity;
        s.arm_l_tau_nm = ls->torque;
        s.arm_l_temp_c = clampTemp(ls->temperature);
    }
    if (rs) {
        s.arm_r_pos_rad = -rs->position;
        s.arm_r_vel_rad_s = -rs->velocity;
        s.arm_r_tau_nm = -rs->torque;
        s.arm_r_temp_c = clampTemp(rs->temperature);
    }
    s.drive_l = g_driveManager.getLeftDrive();
    s.drive_r = g_driveManager.getRightDrive();
    if (ls && ls->voltage > 0.1f) {
        s.vbus_v = ls->voltage;
    } else if (rs && rs->voltage > 0.1f) {
        s.vbus_v = rs->voltage;
    }

    s.stick_lx = in.lx;
    s.stick_ly = in.ly;
    s.stick_rx = in.rx;
    s.stick_ry = in.ry;
    s.trig_l2 = (uint16_t)(in.l2 < 0 ? 0 : in.l2);
    s.trig_r2 = (uint16_t)(in.r2 < 0 ? 0 : in.r2);
    s.buttons = in.buttons;
    s.misc_buttons = (uint8_t)in.miscButtons;
    s.dpad = in.dpad;

    g_telemetry.push(s);

    // Motor fault edges
    uint8_t fl = s.arm_l_fault;
    uint8_t fr = s.arm_r_fault;
    if (fl & ~s_prevFaultL) {
        recordEvent(telemetry::EV_MOTOR_FAULT, (float)leftId, (float)fl);
    }
    if (fr & ~s_prevFaultR) {
        recordEvent(telemetry::EV_MOTOR_FAULT, (float)rightId, (float)fr);
    }
    s_prevFaultL = fl;
    s_prevFaultR = fr;
}

void robotControlPostUpdate(bool imuTicked) {
    uint8_t ndPhase = NDP_IDLE;
    switch (noseDownState()) {
        case ND_SELF_RIGHTING: ndPhase = NDP_SELF_RIGHTING; break;
        case ND_TIPPING: ndPhase = NDP_TIPPING; break;
        case ND_BALANCING: ndPhase = NDP_BALANCING; break;
        case ND_EXITING: ndPhase = NDP_EXITING; break;
        default: break;
    }
    uint8_t srPhase = SRP_IDLE;
    switch (selfRightState()) {
        case SR_PREP: srPhase = SRP_PREP; break;
        case SR_PUSH: srPhase = SRP_PUSH; break;
        case SR_DONE: srPhase = SRP_DONE; break;
        default: break;
    }
    uint8_t mode = computeMode(g_otaActive, g_arbiter.estopped(), ndPhase, srPhase, armGroundSlapRunning());
    if (mode != s_mode) {
        recordEvent(telemetry::EV_MODE_CHANGE, (float)s_mode, (float)mode);
        if (s_mode == telemetry::MODE_IDLE) {
            s_armOverride.active = false;  // a state machine owns the arms now
        }
        s_mode = mode;
    }

    // Motion idle: no state machine, wheels within +-0.02, arms not moving.
    // Required for OTA_BEGIN, REBOOT, WiFi on/off and confirming new firmware.
    bool idle = selfRightState() == SR_IDLE && noseDownState() == ND_IDLE && !armGroundSlapRunning() &&
                fabsf(g_driveManager.getLeftDrive()) <= 0.02f && fabsf(g_driveManager.getRightDrive()) <= 0.02f;
    if (idle) {
        const RobstrideMotorStatus* ls = statusForId(resolveLeftMotorId());
        const RobstrideMotorStatus* rs = statusForId(resolveRightMotorId());
        if ((ls && !ls->stale && fabsf(ls->velocity) >= 0.3f) || (rs && !rs->stale && fabsf(rs->velocity) >= 0.3f)) {
            idle = false;
        }
    }
    s_motionIdle = idle;

    if (imuTicked) {
        recordSample();
    }

    // Requests are one-shot: drop any the state machines did not take.
    s_requests = 0;
}

// ---------------------------------------------------------------------------
// State accessors
// ---------------------------------------------------------------------------

uint8_t robotMode() {
    return s_mode;
}

bool robotIsIdle() {
    return s_mode == telemetry::MODE_IDLE;
}

bool robotMotionIdle() {
    return s_motionIdle;
}

void robotPrepareForOta() {
    // Arms that are merely holding a pose are slackened; wheels go neutral
    // now (not on the next drive tick) and all input is blocked by OTA mode.
    clearLinkOverrides();
    armStopMotors("OTA");
    g_driveManager.setForceNeutral(true);
    s_wasOta = true;
}

bool robotMotorsActive() {
    if (s_mode != telemetry::MODE_IDLE) {
        return true;
    }
    const RobstrideMotorStatus* ls = statusForId(resolveLeftMotorId());
    const RobstrideMotorStatus* rs = statusForId(resolveRightMotorId());
    if ((ls && ls->enabled && !ls->stale) || (rs && rs->enabled && !rs->stale)) {
        return true;
    }
    return fabsf(g_driveManager.getLeftDrive()) > 0.01f || fabsf(g_driveManager.getRightDrive()) > 0.01f;
}

uint8_t robotInputSource() {
    switch (g_controllerManager.getActiveSource()) {
        case InputSource::Gamepad: return telemetry::INPUT_GAMEPAD;
        case InputSource::Link: return telemetry::INPUT_LINK;
        default: return telemetry::INPUT_NONE;
    }
}

bool robotConsumeRequest(uint32_t req) {
    if (s_requests & req) {
        s_requests &= ~req;
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// Link entry points
// ---------------------------------------------------------------------------

void robotSetVirtualGamepad(const GamepadPayload& g) {
    syncLeaseEpoch();
    g_controllerManager.setLinkInput(g.lx, g.ly, g.rx, g.ry, g.l2, g.r2, g.buttons, g.misc, g.dpad);
}

void robotSetArmTarget(float left, float right) {
    syncLeaseEpoch();
    if (selfRightState() != SR_IDLE || noseDownState() != ND_IDLE) {
        return;  // a state machine owns the arms
    }
    s_armOverride.left = left;
    s_armOverride.right = right;
    if (!s_armOverride.active) {
        s_armOverride.active = true;
        s_armOverride.lastSendMs = 0;
    }
    releaseSlackHold("ARM_TARGET");
}

void robotSetDrive(float left, float right) {
    syncLeaseEpoch();
    g_driveManager.setOverride(left, right);
}

uint8_t robotAction(uint8_t action, float arg0, float arg1) {
    (void)arg0;
    (void)arg1;
    syncLeaseEpoch();
    bool srIdle = selfRightState() == SR_IDLE;
    bool ndIdle = noseDownState() == ND_IDLE;

    switch (action) {
        case ACT_BALANCE_START:  // X press from idle
            if (!ndIdle) {
                return ST_NOT_ALLOWED;
            }
            if (!srIdle) {
                return ST_BUSY;
            }
            s_armOverride.active = false;
            releaseSlackHold("BALANCE_START");
            s_requests |= REQ_X;
            return ST_OK;

        case ACT_BALANCE_STOP:  // X press while balancing
            if (noseDownState() != ND_BALANCING) {
                return ST_NOT_ALLOWED;
            }
            s_requests |= REQ_X;
            return ST_OK;

        case ACT_SELF_RIGHT:  // Select press
            if (!srIdle || !ndIdle) {
                return ST_BUSY;
            }
            s_armOverride.active = false;
            releaseSlackHold("SELF_RIGHT");
            s_requests |= REQ_SELECT;
            return ST_OK;

        case ACT_SET_ZERO:  // Sys press
            if (!srIdle || !ndIdle) {
                return ST_BUSY;
            }
            releaseSlackHold("SET_ZERO");
            s_requests |= REQ_SYS;
            return ST_OK;

        case ACT_ARMS_HOME:
            if (!srIdle || !ndIdle) {
                return ST_BUSY;
            }
            s_armOverride.active = false;
            releaseSlackHold("ARMS_HOME");
            armResetPoseState();
            commandArms(0.0f, 0.0f);
            LOG_INFO(TAG, "ARMS_HOME -- arm state reset, arms to Front");
            return ST_OK;

        case ACT_MOTORS_OFF:
            // Like a gamepad disconnect (state machines abort, arm state
            // resets), and the arms stay slack until new arm input. The link's
            // virtual gamepad is cleared so a held stick cannot re-enable them.
            s_armOverride.active = false;
            g_controllerManager.clearLinkInput();
            armStopMotors("MOTORS_OFF");
            s_inputLostPulse = true;
            engageSlackHold("MOTORS_OFF");
            return ST_OK;

        default:
            return ST_BAD_ARG;
    }
}
