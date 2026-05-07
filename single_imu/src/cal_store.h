#pragma once
#include "gyro_cal.h"
#include "mag_cal.h"
#include "fusion.h"   // Quaternion

// ─── Persistent calibration storage (ESP32 NVS via Preferences) ──────────
//
// All calibration is stored in NVS namespace "imu_cal" so it survives
// power cycles and firmware re-flashes (unless NVS partition is erased).
//
// Call cal_store_load_all() early in setup() to restore a previous session.
// Call cal_store_save_all() after any successful calibration step.

// Load all calibration from NVS.  Fields not yet stored are left at
// their default (invalid) state.  Returns true if anything was loaded.
bool cal_store_load_all(GyroCal &gyro, MagCal &mag, Quaternion &q_zero,
                        bool &zero_valid);

// Save current calibration state to NVS.
void cal_store_save_all(const GyroCal &gyro, const MagCal &mag,
                        const Quaternion &q_zero, bool zero_valid);

// Erase all stored calibration ("cal clear" command).
void cal_store_clear_all();
