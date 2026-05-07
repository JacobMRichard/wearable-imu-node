#pragma once
#include <stdint.h>
#include <stdbool.h>

// ─── Stored magnetometer calibration ─────────────────────────────────────
// Hard iron: DC offset caused by permanent magnetic sources on the PCB
//            (traces, connectors, regulator).  Subtracted from every reading.
// Soft iron: per-axis scale factor that normalises the distorted ellipsoid
//            back to a sphere.  Applied after hard iron correction.
struct MagCal {
    float offset_x, offset_y, offset_z;   // hard iron  (µT)
    float scale_x,  scale_y,  scale_z;    // soft iron  (dimensionless, ≈1.0 ideal)
    bool  valid;                           // true once a successful calibration ran
};

// ─── Online min/max collector (active during "cal mag" session) ───────────
struct MagCalCollector {
    float min_x, max_x;
    float min_y, max_y;
    float min_z, max_z;
    uint16_t count;
    bool     active;
};

// Initialise the collector — call when "cal mag start" is received.
void mag_cal_collect_start(MagCalCollector &c);

// Feed one magnetometer reading into the collector.
// Call every sample while c.active == true.
void mag_cal_collect_feed(MagCalCollector &c, float mx, float my, float mz);

// Finish collection and compute MagCal from min/max extents.
// Returns true if enough samples were collected; populates cal on success.
bool mag_cal_collect_finish(MagCalCollector &c, MagCal &cal);

// Apply the calibration to a raw magnetometer reading in-place.
// No-op when cal.valid == false.
void mag_apply(float &mx, float &my, float &mz, const MagCal &cal);
