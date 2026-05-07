#include "gyro_cal.h"
#include "config.h"
#include <Arduino.h>

bool gyro_calibrate(GyroCal &cal, uint16_t n_samples) {
    cal = {};

    // Wait for gyro power-on transient to settle.
    delay(GYRO_CAL_SETTLE_MS);

    // Discard warm-up reads to flush any residual transient.
    for (uint16_t i = 0; i < GYRO_CAL_WARMUP; i++) {
        RawSample discard;
        imu_read(discard);
        delayMicroseconds(TARGET_PERIOD_US);
    }

    double   sum_x = 0.0, sum_y = 0.0, sum_z = 0.0, sum_t = 0.0;
    uint16_t good  = 0;

    for (uint16_t i = 0; i < n_samples; i++) {
        RawSample s;
        if (imu_read(s)) {
            sum_x += s.gyro_x_dps;
            sum_y += s.gyro_y_dps;
            sum_z += s.gyro_z_dps;
            sum_t += s.temp_c;
            good++;
        }
        delayMicroseconds(TARGET_PERIOD_US);
    }

    if (good < (uint16_t)(n_samples * 3 / 4)) {
        return false;
    }

    cal.bias_x_dps   = (float)(sum_x / good);
    cal.bias_y_dps   = (float)(sum_y / good);
    cal.bias_z_dps   = (float)(sum_z / good);
    cal.temp_at_cal  = (float)(sum_t / good);
    cal.calibrated   = true;
    cal.sample_count = good;
    return true;
}

void gyro_apply_bias(RawSample &s, const GyroCal &cal) {
    if (!cal.calibrated) return;
    s.gyro_x_dps -= cal.bias_x_dps;
    s.gyro_y_dps -= cal.bias_y_dps;
    s.gyro_z_dps -= cal.bias_z_dps;
}
