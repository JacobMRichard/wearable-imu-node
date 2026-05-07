#pragma once
#include <stdint.h>
#include <stdbool.h>

struct HealthStats {
    uint32_t total_samples;
    uint32_t read_fail_count;
    uint32_t timing_overrun_count;
    uint8_t  consecutive_fail_count;  // resets to 0 on any success
    bool     imu_ok;  // false only after HEALTH_FAIL_THRESHOLD consecutive fails
};

// Global instance — owned by health.cpp, used by main and serial_output
extern HealthStats g_health;

void health_init();
void health_record_sample(bool read_ok, bool timing_overrun);
