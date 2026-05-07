#include "serial_output.h"
#include "config.h"

static void print_vec3(const __FlashStringHelper *key,
                       float x, float y, float z, int dec) {
    Serial.print(F(",\""));
    Serial.print(key);
    Serial.print(F("\":{\"x\":"));
    Serial.print(x, dec);
    Serial.print(F(",\"y\":"));
    Serial.print(y, dec);
    Serial.print(F(",\"z\":"));
    Serial.print(z, dec);
    Serial.print(F("}"));
}

// ─── Banner ──────────────────────────────────────────────────────────────

void serial_print_banner() {
    Serial.println(F("================================"));
    Serial.println(F("  IMU Node  v0.4  (Phase 4)"));
    Serial.println(F("================================"));
    Serial.print(F("  Sample rate : ")); Serial.print(TARGET_HZ);    Serial.println(F(" Hz"));
    Serial.print(F("  Print rate  : ")); Serial.print(PRINT_HZ);     Serial.println(F(" Hz (default)"));
    Serial.print(F("  Accel range : +/- ")); Serial.print(ACCEL_RANGE_G);   Serial.println(F(" g"));
    Serial.print(F("  Gyro range  : +/- ")); Serial.print(GYRO_RANGE_DPS); Serial.println(F(" dps"));
    if (fusion_get_algo() == FUSION_MAHONY) {
        Serial.print(F("  Fusion algo : MAHONY  Kp="));
        Serial.print(MAHONY_KP_RUNNING, 4);
        Serial.print(F("  Ki="));
        Serial.print(MAHONY_KI, 4);
        Serial.print(F("  (conv Kp="));
        Serial.print(MAHONY_KP_CONVERGING, 4);
        Serial.println(F(")"));
    } else {
        Serial.print(F("  Fusion algo : MADGWICK  beta="));
        Serial.print(MADGWICK_BETA_RUNNING, 4);
        Serial.print(F("  (conv beta="));
        Serial.print(MADGWICK_BETA_CONVERGING, 4);
        Serial.println(F(")"));
    }
    Serial.println(F("  Type 'help' for commands"));
    Serial.println(F("================================"));
}

// ─── Sample JSON line ─────────────────────────────────────────────────────

void serial_print_sample(uint32_t seq, uint32_t t_us, int32_t dt_us,
                         const RawSample   &s,
                         const GyroCal     &gyro_cal,
                         const MagCal      &mag_cal,
                         const FusionState &fusion,
                         const EulerAngles &euler_rel,
                         bool               zero_set,
                         const HealthStats &h) {

    Serial.print(F("{\"seq\":"));   Serial.print(seq);
    Serial.print(F(",\"t_us\":"));  Serial.print(t_us);
    Serial.print(F(",\"dt_us\":")); Serial.print(dt_us);

    print_vec3(F("accel_g"),   s.accel_x_g,  s.accel_y_g,  s.accel_z_g,  4);
    print_vec3(F("gyro_dps"),  s.gyro_x_dps, s.gyro_y_dps, s.gyro_z_dps, 3);

    // Magnetometer — raw-after-cal values
    Serial.print(F(",\"mag_uT\":{\"x\":"));
    Serial.print(s.mag_x_uT, 2);
    Serial.print(F(",\"y\":"));
    Serial.print(s.mag_y_uT, 2);
    Serial.print(F(",\"z\":"));
    Serial.print(s.mag_z_uT, 2);
    Serial.print(F(",\"valid\":"));
    Serial.print(s.mag_valid ? F("true") : F("false"));
    Serial.print(F("}"));

    // Quaternion
    Serial.print(F(",\"quat\":{\"w\":"));
    Serial.print(fusion.quat.w, 4);
    Serial.print(F(",\"x\":"));
    Serial.print(fusion.quat.x, 4);
    Serial.print(F(",\"y\":"));
    Serial.print(fusion.quat.y, 4);
    Serial.print(F(",\"z\":"));
    Serial.print(fusion.quat.z, 4);
    Serial.print(F("}"));

    // Absolute Euler
    Serial.print(F(",\"euler_deg\":{\"roll\":"));
    Serial.print(fusion.euler.roll_deg,  2);
    Serial.print(F(",\"pitch\":"));
    Serial.print(fusion.euler.pitch_deg, 2);
    Serial.print(F(",\"yaw\":"));
    Serial.print(fusion.euler.yaw_deg,   2);
    Serial.print(F("}"));

    // Relative Euler (relative to stored zero reference)
    Serial.print(F(",\"euler_rel_deg\":{\"roll\":"));
    Serial.print(euler_rel.roll_deg,  2);
    Serial.print(F(",\"pitch\":"));
    Serial.print(euler_rel.pitch_deg, 2);
    Serial.print(F(",\"yaw\":"));
    Serial.print(euler_rel.yaw_deg,   2);
    Serial.print(F("}"));

    Serial.print(F(",\"temp_c\":"));    Serial.print(s.temp_c, 1);

    Serial.print(F(",\"imu_ok\":"));
    Serial.print(h.imu_ok ? F("true") : F("false"));

    Serial.print(F(",\"gyro_calibrated\":"));
    Serial.print(gyro_cal.calibrated ? F("true") : F("false"));

    Serial.print(F(",\"gyro_temp_warn\":"));
    {
        bool temp_warn = gyro_cal.calibrated &&
                         fabsf(s.temp_c - gyro_cal.temp_at_cal) > GYRO_TEMP_WARN_C;
        Serial.print(temp_warn ? F("true") : F("false"));
    }

    Serial.print(F(",\"mag_calibrated\":"));
    Serial.print(mag_cal.valid ? F("true") : F("false"));

    Serial.print(F(",\"mag_disturbed\":"));
    Serial.print(fusion.mag_disturbed ? F("true") : F("false"));

    Serial.print(F(",\"fusion_converged\":"));
    Serial.print(fusion.converged ? F("true") : F("false"));

    Serial.print(F(",\"zero_set\":"));
    Serial.print(zero_set ? F("true") : F("false"));

    Serial.print(F(",\"read_fail_count\":"));
    Serial.print(h.read_fail_count);

    Serial.print(F(",\"timing_overrun_count\":"));
    Serial.print(h.timing_overrun_count);

    Serial.println(F("}"));

    // Extra compact Q: line for the VPython visualizer (imu_visualizer.py).
    // Format: Q:w,x,y,z   — one line, comma-separated, 4 decimal places.
    Serial.print(F("Q:"));
    Serial.print(fusion.quat.w, 4); Serial.print(F(","));
    Serial.print(fusion.quat.x, 4); Serial.print(F(","));
    Serial.print(fusion.quat.y, 4); Serial.print(F(","));
    Serial.println(fusion.quat.z, 4);
}

// ─── One-shot calibration result packets ─────────────────────────────────

void serial_print_cal_gyro(const GyroCal &cal) {
    Serial.print(F("{\"type\":\"cal_gyro\""));
    print_vec3(F("gyro_bias_dps"), cal.bias_x_dps, cal.bias_y_dps, cal.bias_z_dps, 4);
    Serial.print(F(",\"temp_at_cal\":"));  Serial.print(cal.temp_at_cal, 2);
    Serial.print(F(",\"samples\":"));      Serial.print(cal.sample_count);
    Serial.print(F(",\"calibrated\":"));   Serial.print(cal.calibrated ? F("true") : F("false"));
    Serial.println(F("}"));
}

void serial_print_cal_mag(const MagCal &cal) {
    Serial.print(F("{\"type\":\"cal_mag\""));
    print_vec3(F("offset_uT"), cal.offset_x, cal.offset_y, cal.offset_z, 3);
    print_vec3(F("scale"),     cal.scale_x,  cal.scale_y,  cal.scale_z,  4);
    Serial.print(F(",\"valid\":"));
    Serial.print(cal.valid ? F("true") : F("false"));
    Serial.println(F("}"));
}

void serial_print_mag_progress(uint16_t count, uint32_t elapsed_ms, uint32_t total_ms) {
    Serial.print(F("{\"type\":\"mag_prog\",\"n\":"));
    Serial.print(count);
    Serial.print(F(",\"elapsed_ms\":"));
    Serial.print(elapsed_ms);
    Serial.print(F(",\"total_ms\":"));
    Serial.print(total_ms);
    Serial.println(F("}"));
}

// ─── Status dump ──────────────────────────────────────────────────────────

void serial_print_status(const HealthStats &h, const GyroCal &gyro_cal,
                         const MagCal &mag_cal, const FusionState &fusion,
                         bool zero_set) {
    Serial.println(F("--- HEALTH ---"));
    Serial.print(F("  imu_ok               : ")); Serial.println(h.imu_ok ? F("true") : F("false"));
    Serial.print(F("  total_samples        : ")); Serial.println(h.total_samples);
    Serial.print(F("  read_fail_count      : ")); Serial.println(h.read_fail_count);
    Serial.print(F("  timing_overrun_count : ")); Serial.println(h.timing_overrun_count);

    Serial.println(F("--- GYRO CAL ---"));
    Serial.print(F("  calibrated           : ")); Serial.println(gyro_cal.calibrated ? F("true") : F("false"));
    Serial.print(F("  bias (x,y,z) dps     : "));
    Serial.print(gyro_cal.bias_x_dps, 4); Serial.print(F(", "));
    Serial.print(gyro_cal.bias_y_dps, 4); Serial.print(F(", "));
    Serial.println(gyro_cal.bias_z_dps, 4);
    Serial.print(F("  temp_at_cal °C       : ")); Serial.println(gyro_cal.temp_at_cal, 2);

    Serial.println(F("--- MAG CAL ---"));
    Serial.print(F("  valid                : ")); Serial.println(mag_cal.valid ? F("true") : F("false"));
    if (mag_cal.valid) {
        Serial.print(F("  offset (x,y,z) µT   : "));
        Serial.print(mag_cal.offset_x, 3); Serial.print(F(", "));
        Serial.print(mag_cal.offset_y, 3); Serial.print(F(", "));
        Serial.println(mag_cal.offset_z, 3);
        Serial.print(F("  scale  (x,y,z)      : "));
        Serial.print(mag_cal.scale_x, 4); Serial.print(F(", "));
        Serial.print(mag_cal.scale_y, 4); Serial.print(F(", "));
        Serial.println(mag_cal.scale_z, 4);
    }

    Serial.println(F("--- FUSION ---"));
    Serial.print(F("  converged            : ")); Serial.println(fusion.converged ? F("true") : F("false"));
    Serial.print(F("  roll / pitch / yaw   : "));
    Serial.print(fusion.euler.roll_deg,  2); Serial.print(F("  "));
    Serial.print(fusion.euler.pitch_deg, 2); Serial.print(F("  "));
    Serial.println(fusion.euler.yaw_deg, 2);
    Serial.print(F("  zero_set             : ")); Serial.println(zero_set ? F("true") : F("false"));
    Serial.println(F("------------------"));
}

// ─── Help ─────────────────────────────────────────────────────────────────

void serial_print_help() {
    Serial.println(F("--- COMMANDS ---"));
    Serial.println(F("  cal wizard        : guided Gyro > Mag > Zero > Save  (START HERE)"));
    Serial.println(F("  help              : this help"));
    Serial.println(F("  status            : health, cal, and fusion stats"));
    Serial.println(F("  stream on/off     : start/stop JSON stream"));
    Serial.println(F("  rate <Hz>         : set print rate (1-200 Hz)"));
    Serial.println(F("  cal gyro          : re-run gyro bias calibration (keep still!)"));
    Serial.println(F("  cal mag start     : begin magnetometer figure-8 calibration"));
    Serial.println(F("  cal mag stop      : finish calibration early"));
    Serial.println(F("  zero              : set current orientation as reference (tare)"));
    Serial.println(F("  zero clear        : clear stored zero reference"));
    Serial.println(F("  cal save          : save all calibration to flash (NVS)"));
    Serial.println(F("  cal clear         : erase all stored calibration from flash"));
    Serial.println(F("  reset fusion      : re-initialise orientation filter"));
    Serial.println(F("  fusion madgwick   : switch to Madgwick algorithm"));
    Serial.println(F("  fusion mahony     : switch to Mahony algorithm (online bias correction)"));
    Serial.println(F("  fusion status     : show active algorithm"));
    Serial.println(F("----------------"));
}
