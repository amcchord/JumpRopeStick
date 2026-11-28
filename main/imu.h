#pragma once

// =============================================================================
// IMU Module
// =============================================================================
// 100 Hz MPU6886 polling via M5Unified: pitch angle, gyro pitch rate and
// upside-down detection (with hysteresis). Moved out of sketch.cpp unchanged.
//
// Axis mapping (from empirical data):
//   X = vertical (gravity): +1g level, -1g upside-down
//   Y = forward:            -1g nose-up, +1g nose-down
//   Z = lateral (roll):     +1g left-side-down
// =============================================================================

#include <Arduino.h>

// Cross-core flag for drive inversion (read by the drive task via setInverted)
extern volatile bool g_isUpsideDown;

// Capture the reference orientation. Call once in setup() after M5.begin()
// while the robot is flat and level.
void imuBegin();

// Poll the IMU (internally rate-limited to IMU_UPDATE_MS).
// Returns true when a new sample was taken this call.
bool updateIMU();

// Latest pitch in radians (0 = level, negative = nose down).
float imuPitchAngle();

// Latest gyro pitch rate in rad/s (gyro Z), used for the balance D-term.
float imuGyroPitchRate();

// Raw sensor values of the latest sample (sensor frame).
struct ImuRaw {
    float accelX, accelY, accelZ;  // g
    float gyroX, gyroY, gyroZ;     // deg/s
    uint32_t sampleMs;             // millis() of the sample
    uint32_t dtUs;                 // micros() since the previous sample
};
const ImuRaw& imuRaw();
