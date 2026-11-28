// =============================================================================
// Loop Timing Instrumentation - Implementation (moved from sketch.cpp)
// =============================================================================

#include "loop_stats.h"
#include "debug_log.h"
#include "controller_manager.h"
#include "motor_manager.h"

extern MotorManager g_motorManager;

// ---------------------------------------------------------------------------
// Loop timing instrumentation
// ---------------------------------------------------------------------------
static unsigned long s_loopCount = 0;
static unsigned long s_lastTimingLog = 0;
static unsigned long s_totalLoopUs = 0;
static unsigned long s_maxLoopUs = 0;
static unsigned long s_totalM5Us = 0;
static unsigned long s_totalCtrlUs = 0;
static unsigned long s_totalWifiUs = 0;
static unsigned long s_totalDisplayUs = 0;
static unsigned long s_totalMotorUs = 0;
static unsigned long s_maxSinceSampleUs = 0;
static uint16_t s_lastHz = 0;

void loopStatsAdd(LoopSection section, unsigned long us) {
    switch (section) {
        case LOOP_SECTION_M5:      s_totalM5Us += us; break;
        case LOOP_SECTION_CTRL:    s_totalCtrlUs += us; break;
        case LOOP_SECTION_MOTOR:   s_totalMotorUs += us; break;
        case LOOP_SECTION_WIFI:    s_totalWifiUs += us; break;
        case LOOP_SECTION_DISPLAY: s_totalDisplayUs += us; break;
        default: break;
    }
}

void loopStatsEnd(unsigned long loopStart) {
    // Measure total loop time
    unsigned long loopUs = micros() - loopStart;
    s_totalLoopUs += loopUs;
    if (loopUs > s_maxLoopUs) {
        s_maxLoopUs = loopUs;
    }
    if (loopUs > s_maxSinceSampleUs) {
        s_maxSinceSampleUs = loopUs;
    }
    s_loopCount++;

    // Log timing every 2 seconds
    unsigned long now = millis();
    if (now - s_lastTimingLog >= 2000) {
        unsigned long count = s_loopCount;
        if (count > 0) {
            unsigned long avgUs = s_totalLoopUs / count;
            unsigned long hz = (count * 1000) / (now - s_lastTimingLog);
            s_lastHz = (uint16_t)(hz > 65535 ? 65535 : hz);
            LOG_INFO("Main", "Loop: %lu Hz, avg=%lu us, max=%lu us, n=%lu",
                     hz, avgUs, s_maxLoopUs, count);
            LOG_INFO("Main", "  M5=%lu us, Ctrl=%lu us, Motor=%lu us, WiFi=%lu us, Disp=%lu us (avg)",
                     s_totalM5Us / count, s_totalCtrlUs / count,
                     s_totalMotorUs / count,
                     s_totalWifiUs / count, s_totalDisplayUs / count);
            LOG_INFO("Main", "  Controllers=%d, Motors=%d, Heap=%lu",
                     g_controllerManager.getConnectedCount(),
                     g_motorManager.getMotorCount(),
                     (unsigned long)ESP.getFreeHeap());
            // Log motor parameter readback values (debug)
            for (int mi = 0; mi < g_motorManager.getMotorCount(); mi++) {
                const RobstrideMotorStatus& ms = g_motorManager.getMotorStatus(mi);
                uint8_t mId = g_motorManager.getMotorId(mi);
                const char* role = g_motorManager.getRoleLabel(mId);
                LOG_INFO("Main", "  Motor %d [%s]: ppSpd=%.1f ppAcc=%.1f limSpd=%.1f limCur=%.1f vel=%.1f",
                         mId, role, ms.ppSpeed, ms.ppAccel, ms.limitSpd, ms.limitCur, ms.velocity);
            }
        }
        // Reset counters
        s_loopCount = 0;
        s_totalLoopUs = 0;
        s_maxLoopUs = 0;
        s_totalM5Us = 0;
        s_totalCtrlUs = 0;
        s_totalWifiUs = 0;
        s_totalDisplayUs = 0;
        s_totalMotorUs = 0;
        s_lastTimingLog = now;
    }
}

uint32_t loopStatsTakeMaxSinceSample() {
    uint32_t v = (uint32_t)s_maxSinceSampleUs;
    s_maxSinceSampleUs = 0;
    return v;
}

uint16_t loopStatsHz() {
    return s_lastHz;
}
