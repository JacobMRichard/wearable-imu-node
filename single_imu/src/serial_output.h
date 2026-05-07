#pragma once
#include <Arduino.h>
#include "imu_driver.h"
#include "gyro_cal.h"
#include "mag_cal.h"
#include "fusion.h"
#include "health.h"

void serial_print_banner();

// Main data stream packet.  euler_rel is relative to the stored zero
// reference; zero_set indicates whether a reference has been set.
void serial_print_sample(uint32_t seq, uint32_t t_us, int32_t dt_us,
                         const RawSample   &s,
                         const GyroCal     &gyro_cal,
                         const MagCal      &mag_cal,
                         const FusionState &fusion,
                         const EulerAngles &euler_rel,
                         bool               zero_set,
                         const HealthStats &h);

// One-shot packet after successful gyro calibration.
void serial_print_cal_gyro(const GyroCal &cal);

// One-shot packet after successful mag calibration.
void serial_print_cal_mag(const MagCal &cal);

// Progress packet during mag collection (emitted every ~1 s).
void serial_print_mag_progress(uint16_t count, uint32_t elapsed_ms, uint32_t total_ms);

// Human-readable status dump.
void serial_print_status(const HealthStats &h, const GyroCal &gyro_cal,
                         const MagCal &mag_cal, const FusionState &fusion,
                         bool zero_set);

void serial_print_help();
