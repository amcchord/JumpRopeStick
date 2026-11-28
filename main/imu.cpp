// =============================================================================
// IMU Module - Implementation (moved from sketch.cpp)
// =============================================================================

#include "imu.h"
#include "config.h"
#include "debug_log.h"

#include <M5Unified.h>

// ---------------------------------------------------------------------------
// IMU state
// ---------------------------------------------------------------------------
volatile bool g_isUpsideDown = false;         // Cross-core flag for drive inversion
static float s_referenceAccelX = 0.0f;        // Captured at boot (gravity axis reference)
static float s_pitchAngle = 0.0f;             // Current pitch in radians (0=level, neg=nose-down)
static float s_gyroPitchRate = 0.0f;          // Gyro pitch rate for PID D-term (rad/s)
static unsigned long s_lastImuMs = 0;
static ImuRaw s_raw = {};
static unsigned long s_lastSampleUs = 0;

void imuBegin() {
    // Capture IMU reference orientation (robot is flat and level at boot)
    // Axis mapping: X = vertical (gravity), Y = forward, Z = lateral (roll)
    M5.Imu.update();
    auto imuData = M5.Imu.getImuData();
    s_referenceAccelX = imuData.accel.x;
    LOG_INFO("Main", "IMU reference accelX=%.3f", s_referenceAccelX);
}

float imuPitchAngle() {
    return s_pitchAngle;
}

float imuGyroPitchRate() {
    return s_gyroPitchRate;
}

const ImuRaw& imuRaw() {
    return s_raw;
}

// ---------------------------------------------------------------------------
// IMU update -- 100Hz polling, pitch angle, upside-down detection
// ---------------------------------------------------------------------------
bool updateIMU() {
    unsigned long now = millis();
    if (now - s_lastImuMs < IMU_UPDATE_MS) {
        return false;
    }
    s_lastImuMs = now;

    M5.Imu.update();
    auto data = M5.Imu.getImuData();

    // Raw copy for telemetry
    unsigned long nowUs = micros();
    s_raw.accelX = data.accel.x;
    s_raw.accelY = data.accel.y;
    s_raw.accelZ = data.accel.z;
    s_raw.gyroX = data.gyro.x;
    s_raw.gyroY = data.gyro.y;
    s_raw.gyroZ = data.gyro.z;
    s_raw.sampleMs = (uint32_t)now;
    s_raw.dtUs = (s_lastSampleUs == 0) ? 0 : (uint32_t)(nowUs - s_lastSampleUs);
    s_lastSampleUs = nowUs;

    // Axis mapping (from empirical data):
    //   X = vertical (gravity): +1g level, -1g upside-down
    //   Y = forward:            -1g nose-up, +1g nose-down
    //   Z = lateral (roll):     +1g left-side-down

    // Pitch angle: 0 = level, negative = nose tilting down, +90 = nose up, -90 = nose down
    s_pitchAngle = atan2f(-data.accel.y, data.accel.x);

    // Store gyro pitch rate for PID D-term
    // Pitch rotation is around the Z axis (lateral axis)
    // Convert from degrees/s to radians/s
    s_gyroPitchRate = data.gyro.z * (PI / 180.0f);

    // Upside-down detection with hysteresis using accel.x (gravity axis)
    // If accel.x has opposite sign from reference AND exceeds threshold -> upside down
    // If same sign AND exceeds threshold -> right side up
    // Otherwise hold previous value
    if ((data.accel.x * s_referenceAccelX) < 0.0f && fabsf(data.accel.x) > IMU_FLIP_THRESHOLD) {
        g_isUpsideDown = true;
    } else if ((data.accel.x * s_referenceAccelX) > 0.0f && fabsf(data.accel.x) > IMU_FLIP_THRESHOLD) {
        g_isUpsideDown = false;
    }
    // else: hold previous value (hysteresis in the dead zone)

    // Periodic IMU telemetry log (every 500ms)
    static unsigned long s_lastImuLogMs = 0;
    if (now - s_lastImuLogMs >= 500) {
        s_lastImuLogMs = now;
        float pitchDeg = s_pitchAngle * (180.0f / PI);
        LOG_INFO("IMU", "pitch=%.1f deg  accel=(%.2f,%.2f,%.2f)  gyro=(%.1f,%.1f,%.1f)  flip=%s",
                 pitchDeg,
                 data.accel.x, data.accel.y, data.accel.z,
                 data.gyro.x, data.gyro.y, data.gyro.z,
                 g_isUpsideDown ? "YES" : "no");
    }
    return true;
}
