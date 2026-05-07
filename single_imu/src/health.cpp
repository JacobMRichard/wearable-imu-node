#include "health.h"

HealthStats g_health;

// imu_ok goes false only after this many consecutive read failures.
// A single glitch won't flip the flag; a real hardware problem will.
static const uint8_t HEALTH_FAIL_THRESHOLD = 5;

void health_init() {
    g_health.total_samples        = 0;
    g_health.read_fail_count      = 0;
    g_health.timing_overrun_count = 0;
    g_health.consecutive_fail_count = 0;
    g_health.imu_ok               = false;
}

void health_record_sample(bool read_ok, bool timing_overrun) {
    g_health.total_samples++;
    if (read_ok) {
        g_health.consecutive_fail_count = 0;
        g_health.imu_ok = true;
    } else {
        g_health.read_fail_count++;
        if (g_health.consecutive_fail_count < 255)
            g_health.consecutive_fail_count++;
        if (g_health.consecutive_fail_count >= HEALTH_FAIL_THRESHOLD)
            g_health.imu_ok = false;
    }
    if (timing_overrun) {
        g_health.timing_overrun_count++;
    }
}
