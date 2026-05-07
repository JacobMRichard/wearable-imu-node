#include "cal_store.h"
#include <Preferences.h>
#include <math.h>

static const char* NS = "imu_cal";

// Plausible bounds — values outside these indicate NVS corruption.
static const float GYRO_BIAS_MAX_DPS  = 50.0f;   // ICM-20948 worst-case drift
static const float MAG_OFFSET_MAX_UT  = 200.0f;  // hard iron offset limit
static const float MAG_SCALE_MIN      = 0.25f;   // soft iron scale bounds
static const float MAG_SCALE_MAX      = 4.0f;

bool cal_store_load_all(GyroCal &gyro, MagCal &mag, Quaternion &q_zero,
                        bool &zero_valid) {
    Preferences p;
    if (!p.begin(NS, /*readOnly=*/true)) {
        return false;
    }

    bool loaded = false;

    // ── Gyro bias ──────────────────────────────────────────────────────
    if (p.isKey("g_ok") && p.getBool("g_ok")) {
        float bx = p.getFloat("g_bx", 0.0f);
        float by = p.getFloat("g_by", 0.0f);
        float bz = p.getFloat("g_bz", 0.0f);
        float tc = p.getFloat("g_tc", 25.0f);
        if (isfinite(bx) && isfinite(by) && isfinite(bz) && isfinite(tc) &&
            fabsf(bx) < GYRO_BIAS_MAX_DPS &&
            fabsf(by) < GYRO_BIAS_MAX_DPS &&
            fabsf(bz) < GYRO_BIAS_MAX_DPS) {
            gyro.bias_x_dps   = bx;
            gyro.bias_y_dps   = by;
            gyro.bias_z_dps   = bz;
            gyro.temp_at_cal  = tc;
            gyro.sample_count = (uint16_t)p.getUInt("g_n", 0);
            gyro.calibrated   = true;
            loaded = true;
        }
        // else: silently ignore corrupt entry; firmware will re-calibrate
    }

    // ── Mag calibration ────────────────────────────────────────────────
    if (p.isKey("m_ok") && p.getBool("m_ok")) {
        float ox = p.getFloat("m_ox", 0.0f);
        float oy = p.getFloat("m_oy", 0.0f);
        float oz = p.getFloat("m_oz", 0.0f);
        float sx = p.getFloat("m_sx", 1.0f);
        float sy = p.getFloat("m_sy", 1.0f);
        float sz = p.getFloat("m_sz", 1.0f);
        if (isfinite(ox) && isfinite(oy) && isfinite(oz) &&
            isfinite(sx) && isfinite(sy) && isfinite(sz) &&
            fabsf(ox) < MAG_OFFSET_MAX_UT &&
            fabsf(oy) < MAG_OFFSET_MAX_UT &&
            fabsf(oz) < MAG_OFFSET_MAX_UT &&
            sx >= MAG_SCALE_MIN && sx <= MAG_SCALE_MAX &&
            sy >= MAG_SCALE_MIN && sy <= MAG_SCALE_MAX &&
            sz >= MAG_SCALE_MIN && sz <= MAG_SCALE_MAX) {
            mag.offset_x = ox;  mag.offset_y = oy;  mag.offset_z = oz;
            mag.scale_x  = sx;  mag.scale_y  = sy;  mag.scale_z  = sz;
            mag.valid    = true;
            loaded = true;
        }
    }

    // ── Zero reference quaternion ──────────────────────────────────────
    if (p.isKey("z_ok") && p.getBool("z_ok")) {
        float qw = p.getFloat("z_qw", 1.0f);
        float qx = p.getFloat("z_qx", 0.0f);
        float qy = p.getFloat("z_qy", 0.0f);
        float qz = p.getFloat("z_qz", 0.0f);
        float qnorm = qw*qw + qx*qx + qy*qy + qz*qz;
        // Accept only if it's a unit quaternion (norm within 10% of 1.0)
        if (isfinite(qnorm) && fabsf(qnorm - 1.0f) < 0.1f) {
            q_zero.w   = qw;  q_zero.x = qx;
            q_zero.y   = qy;  q_zero.z = qz;
            zero_valid = true;
            loaded = true;
        }
    }

    p.end();
    return loaded;
}

void cal_store_save_all(const GyroCal &gyro, const MagCal &mag,
                        const Quaternion &q_zero, bool zero_valid) {
    Preferences p;
    if (!p.begin(NS, /*readOnly=*/false)) return;

    // ── Gyro ───────────────────────────────────────────────────────────
    p.putBool ("g_ok", gyro.calibrated);
    if (gyro.calibrated) {
        p.putFloat("g_bx", gyro.bias_x_dps);
        p.putFloat("g_by", gyro.bias_y_dps);
        p.putFloat("g_bz", gyro.bias_z_dps);
        p.putFloat("g_tc", gyro.temp_at_cal);
        p.putUInt ("g_n",  gyro.sample_count);
    }

    // ── Mag ────────────────────────────────────────────────────────────
    p.putBool("m_ok", mag.valid);
    if (mag.valid) {
        p.putFloat("m_ox", mag.offset_x);
        p.putFloat("m_oy", mag.offset_y);
        p.putFloat("m_oz", mag.offset_z);
        p.putFloat("m_sx", mag.scale_x);
        p.putFloat("m_sy", mag.scale_y);
        p.putFloat("m_sz", mag.scale_z);
    }

    // ── Zero ───────────────────────────────────────────────────────────
    p.putBool("z_ok", zero_valid);
    if (zero_valid) {
        p.putFloat("z_qw", q_zero.w);
        p.putFloat("z_qx", q_zero.x);
        p.putFloat("z_qy", q_zero.y);
        p.putFloat("z_qz", q_zero.z);
    }

    p.end();
}

void cal_store_clear_all() {
    Preferences p;
    if (!p.begin(NS, false)) return;
    p.clear();
    p.end();
}
