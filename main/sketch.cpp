// =============================================================================
// JumpRopeStick - Main Application (Arduino setup/loop)
// =============================================================================
// This runs on CPU1. Bluepad32/BTstack runs on CPU0.
// All application modules are initialized and updated here; the control
// logic lives in its own modules:
//   imu.cpp          IMU polling, pitch, upside-down detection
//   arm_control.cpp  trim, stick/preset/trigger arm control, ground slap
//   self_right.cpp   Select self-righting state machine
//   nose_down.cpp    X nose-down balance state machine
//   loop_stats.cpp   loop timing instrumentation
//   robot_control.cpp mode, e-stop/lease effects, active input, telemetry
//   ble_link.cpp     BTstack GATT server for the Core2 bridge
//   link_service.cpp link dispatcher for BLE and WiFi /api/link
//   ota_manager.cpp  OTA session (WiFi + link), rollback confirmation
// =============================================================================

#include "sdkconfig.h"

#include <Arduino.h>
#include <M5Unified.h>
#include <Bluepad32.h>

#include "config.h"
#include "debug_log.h"
#include "wifi_manager.h"
#include "web_server.h"
#include "controller_manager.h"
#include "drive_manager.h"
#include "motor_manager.h"
#include "display_manager.h"
#include "settings_manager.h"
#include "imu.h"
#include "arm_control.h"
#include "self_right.h"
#include "nose_down.h"
#include "loop_stats.h"
#include "robot_platform.h"
#include "robot_control.h"
#include "ble_link.h"
#include "link_service.h"
#include "ota_manager.h"

#include "esp_coexist.h"

using namespace jrs::robot;

// ---------------------------------------------------------------------------
// Global module instances
// ---------------------------------------------------------------------------
WiFiManager g_wifiManager;
WebServerManager g_webServer;
// g_controllerManager is defined in controller_manager.cpp
DriveManager g_driveManager;
MotorManager g_motorManager;
DisplayManager g_displayManager;
SettingsManager g_settingsManager;

// Track whether the web server has been started
static bool s_webServerStarted = false;

// Web-accessible copies of state (read by web_server.cpp)
float g_pitchAngleForWeb = 0.0f;
int g_selfRightStateForWeb = 0;
int g_noseDownStateForWeb = 0;

// ---------------------------------------------------------------------------
// Arduino setup - runs once on CPU1
// ---------------------------------------------------------------------------
void setup() {
    // -----------------------------------------------------------------------
    // CRITICAL: Set HOLD pin HIGH to keep the device powered on.
    // Without this, the M5StickC Plus 2 will shut down when the button
    // is released.
    // -----------------------------------------------------------------------
    pinMode(PIN_HOLD, OUTPUT);
    digitalWrite(PIN_HOLD, HIGH);

    // Initialize serial debug logging
    debugLogInit();

    // Initialize M5Unified (handles display, IMU, buttons, etc.)
    auto cfg = M5.config();
    M5.begin(cfg);

    LOG_INFO("Main", "M5Unified initialized");

    // Runtime params (defaults = config.h; saved values from NVS)
    paramsBegin();

    // Telemetry + event rings (PSRAM), boot event
    robotControlBegin();

    // OTA state (rollback pending-verify check)
    otaManagerBegin();

    // Capture IMU reference orientation (robot is flat and level at boot)
    imuBegin();

    // Initialize display
    g_displayManager.begin();

    // Initialize WiFi (unless disabled with the runtime param wifi.enabled)
    g_wifiManager.begin(paramI(P_WIFI_ENABLED) != 0);

    // Balance WiFi and Bluetooth in the coexistence arbiter.
    // ESP32 shares a single 2.4GHz radio between WiFi and BT.
    esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
    LOG_INFO("Main", "Coex preference set to BALANCE");

    // Initialize Bluepad32 controller manager
    g_controllerManager.begin();

    // BLE link GATT server + advertising (BTstack, next to Bluepad32)
    bleLinkBegin();
    linkServiceBegin();

    // Initialize DSHOT drive (spawns drive task on CPU0)
    g_driveManager.begin();

    // Initialize CAN bus motor manager (TWAI + motor scan)
    g_motorManager.begin();

    // Initialize settings manager (loads presets + speed limit from NVS)
    g_settingsManager.begin();

    LOG_INFO("Main", "Setup complete. Entering main loop.");
    LOG_INFO("Main", "Free heap: %lu bytes", (unsigned long)ESP.getFreeHeap());
    LOG_INFO("Main", "Free PSRAM: %lu bytes", (unsigned long)ESP.getFreePsram());
}

// ---------------------------------------------------------------------------
// Arduino loop - runs repeatedly on CPU1
// ---------------------------------------------------------------------------
void loop() {
    unsigned long loopStart = micros();
    unsigned long t0, t1;

    // Update M5 button states
    t0 = micros();
    M5.update();
    t1 = micros();
    loopStatsAdd(LOOP_SECTION_M5, t1 - t0);

    // 1. Poll Bluepad32 for controller input
    t0 = micros();
    g_controllerManager.update();
    t1 = micros();
    loopStatsAdd(LOOP_SECTION_CTRL, t1 - t0);

    // (Drive runs on its own FreeRTOS task on CPU0 -- no update() call needed)

    // 1-. Link messages (BLE + WiFi /api/link), then lease / e-stop / OTA
    //     effects and the choice of the active input
    linkServicePoll();
    robotControlPreUpdate();

    // 1a. Update IMU: pitch angle, upside-down detection (100Hz internally rate-limited)
    bool imuTicked = updateIMU();

    // 1a2. Push inversion flag to drive task
    g_driveManager.setInverted(g_isUpsideDown);

    // 1b. Process motor trim (d-pad nudge + Sys zero)
    processTrim();

    // 1b2. Process self-righting (Select button)
    processSelfRight();

    // 1b3. Process nose-down balance (X button); controller math per IMU tick
    processNoseDown(imuTicked);

    // 1c. Process left stick motor control (jog + difference)
    // Skipped when self-righting or nose-down mode is active to prevent interference
    // A link ARM_TARGET override replaces stick control while it is active.
    if (selfRightState() == SR_IDLE && noseDownState() == ND_IDLE) {
        if (robotArmOverrideActive()) {
            robotApplyArmOverride();
        } else {
            processStickControl();
        }
    }

    // 1d. Push motor tuning params to running motors if changed via web UI.
    armPushMotorParamsIfDirty();

    // Update web-accessible state copies
    g_pitchAngleForWeb = imuPitchAngle();
    g_selfRightStateForWeb = (int)selfRightState();
    g_noseDownStateForWeb = (int)noseDownState();

    // 1e. Mode tracking, telemetry sample (100 Hz), events
    robotControlPostUpdate(imuTicked);

    // 2. Poll CAN bus for motor feedback
    t0 = micros();
    g_motorManager.poll();
    t1 = micros();
    loopStatsAdd(LOOP_SECTION_MOTOR, t1 - t0);

    // 3. Maintain WiFi connection (handles reconnect); wifi.enabled can
    //    switch the radio off/on at runtime (link ACT_WIFI_ENABLE / PARAM_SET)
    t0 = micros();
    //    (deferred until motion idle: WiFi.mode() stalls the loop > 100 ms)
    bool wifiWanted = paramI(P_WIFI_ENABLED) != 0;
    if (wifiWanted != g_wifiManager.isEnabled() && robotMotionIdle()) {
        g_wifiManager.setEnabled(wifiWanted);
    }
    g_wifiManager.loop();
    t1 = micros();
    loopStatsAdd(LOOP_SECTION_WIFI, t1 - t0);

    // 4. Start web server once WiFi connects for the first time
    if (!s_webServerStarted && g_wifiManager.isConnected()) {
        g_webServer.begin();
        s_webServerStarted = true;
        LOG_INFO("Main", "Web dashboard: http://%s/", g_wifiManager.getIP().c_str());
    }

    // 5. Update the display (rate-limited internally)
    t0 = micros();
    g_displayManager.update();
    t1 = micros();
    loopStatsAdd(LOOP_SECTION_DISPLAY, t1 - t0);

    // Periodic motor speed parameter readback (debug)
    armPollParamReadback();

    // 6. Link streams (TELEM / STATUS / EVENT / LOG / DUMP) and OTA upkeep
    linkServicePump();
    otaService();

    // Loop timing: total, max, periodic log
    loopStatsEnd(loopStart);

    // Yield to RTOS to prevent watchdog trigger.
    // Using yield() instead of delay(1) to avoid adding 1ms of unnecessary
    // latency per loop iteration. yield() lets other tasks run without blocking.
    yield();
}
