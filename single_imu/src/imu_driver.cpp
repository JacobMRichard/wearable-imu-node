#include "imu_driver.h"
#include "config.h"
#include <SPI.h>
#include <Adafruit_ICM20948.h>
#include <Adafruit_Sensor.h>

static Adafruit_ICM20948 _icm;

// ─── Range helpers ────────────────────────────────────────────────────────

static icm20948_accel_range_t accel_range_enum() {
#if   ACCEL_RANGE_G == 2
    return ICM20948_ACCEL_RANGE_2_G;
#elif ACCEL_RANGE_G == 4
    return ICM20948_ACCEL_RANGE_4_G;
#elif ACCEL_RANGE_G == 8
    return ICM20948_ACCEL_RANGE_8_G;
#else
    return ICM20948_ACCEL_RANGE_16_G;
#endif
}

static icm20948_gyro_range_t gyro_range_enum() {
#if   GYRO_RANGE_DPS == 250
    return ICM20948_GYRO_RANGE_250_DPS;
#elif GYRO_RANGE_DPS == 500
    return ICM20948_GYRO_RANGE_500_DPS;
#elif GYRO_RANGE_DPS == 1000
    return ICM20948_GYRO_RANGE_1000_DPS;
#else
    return ICM20948_GYRO_RANGE_2000_DPS;
#endif
}

// ─── Public API ──────────────────────────────────────────────────────────

bool imu_init() {
    // Explicit SPI bus init with correct pins for XIAO ESP32-C3.
    SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, /*ss=*/-1);

    if (!_icm.begin_SPI(IMU_CS_PIN, &SPI, IMU_SPI_FREQ)) {
        return false;
    }

    _icm.setAccelRange(accel_range_enum());
    _icm.setGyroRange(gyro_range_enum());

    // Set ODR divisors so sensor outputs faster than our 200 Hz poll.
    // Base rates: accel = 1125 Hz, gyro = 1100 Hz
    // Divisor 4 → accel ≈ 225 Hz, gyro ≈ 220 Hz
    _icm.setAccelRateDivisor(4);
    _icm.setGyroRateDivisor(4);

    // Enable the AK09916 magnetometer at 100 Hz (max for the embedded mag)
    _icm.setMagDataRate(AK09916_MAG_DATARATE_100_HZ);

    return true;
}

bool imu_read(RawSample &out) {
    out = {};

    sensors_event_t accel_ev, gyro_ev, temp_ev, mag_ev;
    if (!_icm.getEvent(&accel_ev, &gyro_ev, &temp_ev, &mag_ev)) {
        return false;
    }

    // Adafruit Unified Sensor returns:
    //   accel in m/s²     → divide by standard gravity to get g
    //   gyro  in rad/s    → multiply by (180/π) to get dps
    //   mag   in µT       → use directly
    constexpr float kG_MS2     = 9.80665f;
    constexpr float kRadToDeg  = 57.2957795f;

    out.accel_x_g  = accel_ev.acceleration.x / kG_MS2;
    out.accel_y_g  = accel_ev.acceleration.y / kG_MS2;
    out.accel_z_g  = accel_ev.acceleration.z / kG_MS2;

    out.gyro_x_dps = gyro_ev.gyro.x * kRadToDeg;
    out.gyro_y_dps = gyro_ev.gyro.y * kRadToDeg;
    out.gyro_z_dps = gyro_ev.gyro.z * kRadToDeg;

    // Magnetometer: mag_ev.magnetic.{x,y,z} in µT.
    // The Adafruit library returns 0,0,0 when no fresh mag data is available;
    // check the sensor type field to distinguish valid from stale/empty.
    out.mag_x_uT  = mag_ev.magnetic.x;
    out.mag_y_uT  = mag_ev.magnetic.y;
    out.mag_z_uT  = mag_ev.magnetic.z;
    out.mag_valid = (mag_ev.type == SENSOR_TYPE_MAGNETIC_FIELD) &&
                    (mag_ev.magnetic.x != 0.0f ||
                     mag_ev.magnetic.y != 0.0f ||
                     mag_ev.magnetic.z != 0.0f);

    out.temp_c = temp_ev.temperature;

    return true;
}
