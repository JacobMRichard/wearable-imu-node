#include <Arduino.h>
#include "config.h"
#include "imu_driver.h"
#include "gyro_cal.h"
#include "mag_cal.h"
#include "fusion.h"
#include "cal_store.h"
#include "health.h"
#include "serial_output.h"

// ─── State ───────────────────────────────────────────────────────────────

static GyroCal      g_gyro_cal;
static MagCal       g_mag_cal;
static FusionState  g_fusion;

// Zero reference — when set, euler_rel is computed relative to this quaternion
static Quaternion   g_q_zero    = {1.0f, 0.0f, 0.0f, 0.0f};
static bool         g_zero_set  = false;

static bool         g_streaming       = true;
static uint32_t     g_seq             = 0;
static uint32_t     g_last_loop_us    = 0;
static uint32_t     g_last_print_us   = 0;
static uint32_t     g_print_period_us = PRINT_PERIOD_US;

// ─── Mag calibration state machine ───────────────────────────────────────

static MagCalCollector g_mag_collector;
static uint32_t        g_mag_cal_start_ms  = 0;
static uint32_t        g_mag_cal_last_prog = 0;  // millis of last progress packet

static bool mag_cal_running() { return g_mag_collector.active; }

static void mag_cal_start() {
    mag_cal_collect_start(g_mag_collector);
    g_mag_cal_start_ms  = millis();
    g_mag_cal_last_prog = g_mag_cal_start_ms;
    Serial.print(F("[MAG CAL] Collecting for "));
    Serial.print(MAG_CAL_DURATION_S);
    Serial.println(F(" s — rotate IMU slowly through all orientations."));
    Serial.println(F("[MAG CAL] Make figure-8 movements, tilting in every direction."));
}

static void mag_cal_stop() {
    if (!mag_cal_running()) return;

    MagCal result;
    if (mag_cal_collect_finish(g_mag_collector, result)) {
        g_mag_cal = result;
        serial_print_cal_mag(g_mag_cal);
        Serial.println(F("[MAG CAL] Success.  Run 'cal save' to persist."));
    } else {
        Serial.print(F("[MAG CAL] FAILED — only "));
        Serial.print(g_mag_collector.count);
        Serial.print(F(" samples (need "));
        Serial.print(MAG_CAL_MIN_SAMPLES);
        Serial.println(F(").  Rotate through more orientations."));
    }
}

// ─── Gyro calibration helper ──────────────────────────────────────────────

static void run_gyro_cal() {
    Serial.print(F("[CAL GYRO] Keep IMU still — settling + "));
    Serial.print(GYRO_CAL_SAMPLES);
    Serial.println(F(" samples..."));

    if (gyro_calibrate(g_gyro_cal, GYRO_CAL_SAMPLES)) {
        float bx = g_gyro_cal.bias_x_dps;
        float by = g_gyro_cal.bias_y_dps;
        float bz = g_gyro_cal.bias_z_dps;
        Serial.print(F("[CAL GYRO] Done.  bias=("));
        Serial.print(bx, 4); Serial.print(F(", "));
        Serial.print(by, 4); Serial.print(F(", "));
        Serial.print(bz, 4); Serial.println(F(") dps"));

        if (fabsf(bx) > GYRO_CAL_WARN_DPS ||
            fabsf(by) > GYRO_CAL_WARN_DPS ||
            fabsf(bz) > GYRO_CAL_WARN_DPS) {
            Serial.println(F("[CAL GYRO] WARNING: large bias — board may have moved."));
        }
        serial_print_cal_gyro(g_gyro_cal);
    } else {
        Serial.println(F("[CAL GYRO] FAILED — too many read errors."));
    }
}

// ─── Serial command parser ────────────────────────────────────────────────

static char    g_cmd_buf[40];
static uint8_t g_cmd_len = 0;

static void handle_command(const char *cmd) {
    if (strcmp(cmd, "help") == 0) {
        serial_print_help();

    } else if (strcmp(cmd, "status") == 0) {
        serial_print_status(g_health, g_gyro_cal, g_mag_cal, g_fusion, g_zero_set);

    } else if (strcmp(cmd, "stream on") == 0) {
        g_streaming = true;
        Serial.println(F("Streaming: ON"));

    } else if (strcmp(cmd, "stream off") == 0) {
        g_streaming = false;
        Serial.println(F("Streaming: OFF"));

    } else if (strncmp(cmd, "rate ", 5) == 0) {
        int hz = atoi(cmd + 5);
        if (hz >= 1 && hz <= (int)TARGET_HZ) {
            g_print_period_us = 1000000UL / (uint32_t)hz;
            Serial.print(F("Print rate: ")); Serial.print(hz); Serial.println(F(" Hz"));
        } else {
            Serial.print(F("Range: 1-")); Serial.println(TARGET_HZ);
        }

    } else if (strcmp(cmd, "cal gyro") == 0) {
        run_gyro_cal();
        fusion_init(g_fusion);

    } else if (strcmp(cmd, "cal mag start") == 0) {
        mag_cal_start();

    } else if (strcmp(cmd, "cal mag stop") == 0) {
        mag_cal_stop();

    } else if (strcmp(cmd, "zero") == 0) {
        if (!g_fusion.converged) {
            Serial.println(F("[ZERO] Warning: filter not yet converged — zero may be inaccurate."));
        }
        g_q_zero   = g_fusion.quat;
        g_zero_set = true;
        Serial.println(F("[ZERO] Reference set.  Run 'cal save' to persist."));
        // Emit a confirmation packet the wizard can detect
        Serial.print(F("{\"type\":\"zeroed\",\"roll\":"));
        Serial.print(g_fusion.euler.roll_deg, 2);
        Serial.print(F(",\"pitch\":"));
        Serial.print(g_fusion.euler.pitch_deg, 2);
        Serial.print(F(",\"yaw\":"));
        Serial.print(g_fusion.euler.yaw_deg, 2);
        Serial.println(F("}"));

    } else if (strcmp(cmd, "zero clear") == 0) {
        g_q_zero   = {1.0f, 0.0f, 0.0f, 0.0f};
        g_zero_set = false;
        Serial.println(F("[ZERO] Reference cleared."));

    } else if (strcmp(cmd, "cal save") == 0) {
        cal_store_save_all(g_gyro_cal, g_mag_cal, g_q_zero, g_zero_set);
        Serial.println(F("[NVS] Calibration saved to flash."));

    } else if (strcmp(cmd, "cal clear") == 0) {
        cal_store_clear_all();
        Serial.println(F("[NVS] All calibration erased from flash."));

    } else if (strcmp(cmd, "reset fusion") == 0) {
        fusion_init(g_fusion);
        Serial.println(F("[FUSION] Filter re-initialised."));

    } else if (strcmp(cmd, "fusion madgwick") == 0) {
        fusion_set_algo(FUSION_MADGWICK);
        fusion_init(g_fusion);
        Serial.println(F("[FUSION] Switched to MADGWICK."));

    } else if (strcmp(cmd, "fusion mahony") == 0) {
        fusion_set_algo(FUSION_MAHONY);
        fusion_init(g_fusion);
        Serial.println(F("[FUSION] Switched to MAHONY."));

    } else if (strcmp(cmd, "fusion status") == 0) {
        Serial.print(F("[FUSION] Algorithm: "));
        Serial.println(fusion_get_algo() == FUSION_MAHONY ? F("MAHONY") : F("MADGWICK"));

    } else {
        Serial.print(F("Unknown: '")); Serial.print(cmd); Serial.println(F("'  (type 'help')"));
    }
}

static void poll_serial_commands() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (g_cmd_len > 0) {
                g_cmd_buf[g_cmd_len] = '\0';
                handle_command(g_cmd_buf);
                g_cmd_len = 0;
            }
        } else if (g_cmd_len < (uint8_t)(sizeof(g_cmd_buf) - 1)) {
            g_cmd_buf[g_cmd_len++] = c;
        }
    }
}

// ─── setup ───────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(SERIAL_BAUD);
    uint32_t wait_start = millis();
    while (!Serial && (millis() - wait_start) < SERIAL_WAIT_MS) { delay(10); }

    Serial.println(F("[BOOT] Serial started"));

    // Try to restore calibration from NVS before anything else.
    // If valid cal exists we skip the blocking gyro cal below.
    bool nvs_loaded = cal_store_load_all(g_gyro_cal, g_mag_cal, g_q_zero, g_zero_set);
    if (nvs_loaded) {
        Serial.println(F("[NVS] Calibration loaded from flash."));
        if (g_gyro_cal.calibrated) {
            Serial.print(F("[NVS] Gyro bias=("));
            Serial.print(g_gyro_cal.bias_x_dps, 4); Serial.print(F(", "));
            Serial.print(g_gyro_cal.bias_y_dps, 4); Serial.print(F(", "));
            Serial.print(g_gyro_cal.bias_z_dps, 4); Serial.println(F(") dps"));
        }
        if (g_mag_cal.valid) Serial.println(F("[NVS] Mag calibration valid."));
        if (g_zero_set)      Serial.println(F("[NVS] Zero reference loaded."));
    }

    Serial.println(F("[BOOT] Initializing SPI + ICM-20948..."));
    if (!imu_init()) {
        Serial.println(F("[FATAL] IMU init FAILED.  Halting."));
        while (true) { delay(1000); }
    }
    Serial.println(F("[BOOT] IMU OK"));

    health_init();
    g_health.imu_ok = true;

    // Run gyro calibration only if we didn't load a valid one from NVS.
    if (!g_gyro_cal.calibrated) {
        run_gyro_cal();
    } else {
        Serial.println(F("[CAL GYRO] Using stored calibration (type 'cal gyro' to redo)."));
        serial_print_cal_gyro(g_gyro_cal);
    }

    fusion_init(g_fusion);
    Serial.println(F("[BOOT] Madgwick filter initialised"));

    serial_print_banner();

    g_last_loop_us  = micros();
    g_last_print_us = micros();
}

// ─── loop ────────────────────────────────────────────────────────────────

void loop() {
    poll_serial_commands();

    // ── Mag cal timeout check ─────────────────────────────────────────
    if (mag_cal_running()) {
        uint32_t now_ms  = millis();
        uint32_t elapsed = now_ms - g_mag_cal_start_ms;
        uint32_t total   = (uint32_t)MAG_CAL_DURATION_S * 1000UL;

        // Emit a progress packet once per second
        if (now_ms - g_mag_cal_last_prog >= 1000) {
            serial_print_mag_progress(g_mag_collector.count, elapsed, total);
            g_mag_cal_last_prog = now_ms;
        }

        if (elapsed >= total) {
            mag_cal_stop();
        }
    }

    // ── Sample timing ─────────────────────────────────────────────────
    uint32_t now     = micros();
    int32_t  elapsed = (int32_t)(now - g_last_loop_us);
    if (elapsed < (int32_t)TARGET_PERIOD_US) return;

    bool overrun   = (elapsed > (int32_t)OVERRUN_THRESHOLD_US);
    g_last_loop_us = now;

    RawSample sample = {};
    bool read_ok = imu_read(sample);

    if (read_ok) {
        gyro_apply_bias(sample, g_gyro_cal);

        // Apply mag calibration before feeding to fusion
        if (g_mag_cal.valid && sample.mag_valid) {
            mag_apply(sample.mag_x_uT, sample.mag_y_uT, sample.mag_z_uT, g_mag_cal);
        }

        // Feed mag readings into collector if calibration is active
        if (mag_cal_running() && sample.mag_valid) {
            mag_cal_collect_feed(g_mag_collector,
                                 sample.mag_x_uT, sample.mag_y_uT, sample.mag_z_uT);
        }

        constexpr float kDegToRad = 1.0f / 57.2957795f;
        float dt_s = elapsed * 1e-6f;

        fusion_update(g_fusion,
                      sample.accel_x_g,        sample.accel_y_g,        sample.accel_z_g,
                      sample.gyro_x_dps  * kDegToRad,
                      sample.gyro_y_dps  * kDegToRad,
                      sample.gyro_z_dps  * kDegToRad,
                      sample.mag_x_uT,          sample.mag_y_uT,          sample.mag_z_uT,
                      sample.mag_valid,
                      dt_s);
    }

    health_record_sample(read_ok, overrun);

    // ── Print ─────────────────────────────────────────────────────────
    if (g_streaming) {
        int32_t since_print = (int32_t)(now - g_last_print_us);
        if (since_print >= (int32_t)g_print_period_us) {
            EulerAngles euler_rel = g_zero_set
                                    ? euler_relative(g_q_zero, g_fusion.quat)
                                    : g_fusion.euler;  // same as absolute when no zero set

            serial_print_sample(g_seq, now, elapsed,
                                 sample, g_gyro_cal, g_mag_cal,
                                 g_fusion, euler_rel, g_zero_set, g_health);
            g_last_print_us = now;
        }
    }

    g_seq++;
}
