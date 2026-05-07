#pragma once
#include <Arduino.h>

// Raw sensor values after unit conversion.
// No calibration, no fusion applied here.
struct RawSample {
    // Accelerometer
    float accel_x_g;    // X in g (m/s² ÷ 9.80665)
    float accel_y_g;    // Y in g
    float accel_z_g;    // Z in g

    // Gyroscope (bias NOT subtracted here — caller does that via gyro_apply_bias)
    float gyro_x_dps;   // X in degrees/s
    float gyro_y_dps;   // Y in degrees/s
    float gyro_z_dps;   // Z in degrees/s

    // Magnetometer (AK09916 inside ICM-20948, via internal I2C)
    float mag_x_uT;     // X in microtesla
    float mag_y_uT;     // Y in microtesla
    float mag_z_uT;     // Z in microtesla
    bool  mag_valid;    // false if mag event had no data this cycle

    // Temperature
    float temp_c;       // on-die temperature in °C
};

// Initialize SPI and the ICM-20948 (including magnetometer).
// Returns true on success, false on failure.
bool imu_init();

// Read one full sample (accel + gyro + mag + temp) from the ICM-20948.
// Fills `out` with converted values on success; zeroes `out` on failure.
// Returns true on success, false on failure.
bool imu_read(RawSample &out);
