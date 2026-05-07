#pragma once

// ─── SPI pins (XIAO ESP32-C3) ─────────────────────────────────────────────
#define IMU_CS_PIN    5
#define SPI_SCK_PIN   8
#define SPI_MISO_PIN  9
#define SPI_MOSI_PIN  10

// ─── Sample timing ─────────────────────────────────────────────────────────
#define TARGET_HZ            200
#define TARGET_PERIOD_US     (1000000UL / TARGET_HZ)
#define OVERRUN_THRESHOLD_US (TARGET_PERIOD_US + 1000UL)

// ─── Serial ────────────────────────────────────────────────────────────────
#define SERIAL_BAUD          230400
#define SERIAL_WAIT_MS       3000

// ─── Print rate ────────────────────────────────────────────────────────────
#define PRINT_HZ             50
#define PRINT_PERIOD_US      (1000000UL / PRINT_HZ)

// ─── IMU sensor ranges ─────────────────────────────────────────────────────
#define ACCEL_RANGE_G        4
#define GYRO_RANGE_DPS       500
#define IMU_SPI_FREQ         1000000UL

// ─── Gyro calibration ──────────────────────────────────────────────────────
// 1 s settle + 50 warm-up reads before accumulating bias samples.
#define GYRO_CAL_SETTLE_MS   1000
#define GYRO_CAL_WARMUP      50
#define GYRO_CAL_SAMPLES     500
// If any axis bias exceeds this, the board moved during calibration.
#define GYRO_CAL_WARN_DPS    8.0f
// Re-calibration is recommended if temperature drifts this far from cal temp.
#define GYRO_TEMP_WARN_C     5.0f

// ─── Magnetometer calibration ──────────────────────────────────────────────
// The wizard collects for MAG_CAL_DURATION_S seconds and uses all valid frames.
// Adafruit library I2C master polls AK09916 at ~2 Hz effective rate.
// 15 s × ~2 Hz ≈ 30 samples — enough for a min/max bounding-box cal if all
// orientations are covered.
#define MAG_CAL_DURATION_S   15
// Minimum unique samples required — 30 is achievable even at the ~2 Hz
// fallback rate.  The important thing is covering all orientations, not count.
#define MAG_CAL_MIN_SAMPLES  25
// Reject the mag correction for one fusion step if the field magnitude deviates
// by more than this fraction from the expected local field strength.
// 0.30 = 30 % — catches motor spikes and steel surface disturbances.
#define MAG_DISTURBANCE_FRAC 0.30f
// Nominal Earth magnetic field magnitude at your bench location.
// Look up yours at: https://www.ngdc.noaa.gov/geomag/calculators/magcalc.shtml
// Typical range: 25 µT (equatorial) – 65 µT (polar).  50 µT is a safe default.
#define MAG_FIELD_NOMINAL_UT 50.0f

// ─── Madgwick AHRS fusion ──────────────────────────────────────────────────
// Two-beta strategy: high gain for fast initial convergence, then lower for
// stable operation.  Converging phase lasts FUSION_CONVERGE_SAMPLES steps.
#define MADGWICK_BETA_CONVERGING  0.5f
#define MADGWICK_BETA_RUNNING     0.033f
#define FUSION_CONVERGE_SAMPLES   400

// ─── Mahony AHRS fusion ────────────────────────────────────────────────────
// Kp : proportional gain  — how hard accel/mag pulls the estimate each step.
//      Higher = faster convergence, more noise.  0.5 is a good starting point.
// Ki : integral gain      — how fast the PI loop cancels gyro bias.
//      0.01 builds up correction slowly; set to 0 to disable bias correction.
#define MAHONY_KP_CONVERGING  5.0f
#define MAHONY_KP_RUNNING     0.5f
#define MAHONY_KI             0.01f
