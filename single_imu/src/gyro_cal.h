#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "imu_driver.h"

struct GyroCal {
    float    bias_x_dps;
    float    bias_y_dps;
    float    bias_z_dps;
    float    temp_at_cal;   // on-die temperature when bias was measured (°C)
    bool     calibrated;
    uint16_t sample_count;
};

// Block for GYRO_CAL_SAMPLES reads (settle + warmup + accumulate), store bias.
// Returns true on success; false if >25% of reads fail.
bool gyro_calibrate(GyroCal &cal, uint16_t n_samples);

// Subtract stored bias from a raw sample in-place.
// No-op when cal.calibrated == false.
void gyro_apply_bias(RawSample &s, const GyroCal &cal);
