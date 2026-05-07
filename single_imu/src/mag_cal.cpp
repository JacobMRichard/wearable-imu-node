#include "mag_cal.h"
#include "config.h"
#include <float.h>    // FLT_MAX

void mag_cal_collect_start(MagCalCollector &c) {
    c.min_x  =  FLT_MAX; c.max_x = -FLT_MAX;
    c.min_y  =  FLT_MAX; c.max_y = -FLT_MAX;
    c.min_z  =  FLT_MAX; c.max_z = -FLT_MAX;
    c.count  = 0;
    c.active = true;
}

void mag_cal_collect_feed(MagCalCollector &c, float mx, float my, float mz) {
    if (!c.active) return;
    if (mx < c.min_x) c.min_x = mx;  if (mx > c.max_x) c.max_x = mx;
    if (my < c.min_y) c.min_y = my;  if (my > c.max_y) c.max_y = my;
    if (mz < c.min_z) c.min_z = mz;  if (mz > c.max_z) c.max_z = mz;
    c.count++;
}

bool mag_cal_collect_finish(MagCalCollector &c, MagCal &cal) {
    c.active = false;

    if (c.count < MAG_CAL_MIN_SAMPLES) {
        return false;
    }

    // Hard iron: centre of the bounding box
    cal.offset_x = (c.max_x + c.min_x) * 0.5f;
    cal.offset_y = (c.max_y + c.min_y) * 0.5f;
    cal.offset_z = (c.max_z + c.min_z) * 0.5f;

    // Soft iron: half-range per axis normalised to the average half-range.
    // This maps the distorted ellipsoid to a sphere of radius avg_r.
    float rx = (c.max_x - c.min_x) * 0.5f;
    float ry = (c.max_y - c.min_y) * 0.5f;
    float rz = (c.max_z - c.min_z) * 0.5f;
    float avg_r = (rx + ry + rz) / 3.0f;

    // Guard against degenerate calibration (near-zero range on any axis means
    // the user did not rotate enough; treat as failure).
    if (rx < 1.0f || ry < 1.0f || rz < 1.0f || avg_r < 1.0f) {
        return false;
    }

    cal.scale_x = avg_r / rx;
    cal.scale_y = avg_r / ry;
    cal.scale_z = avg_r / rz;
    cal.valid   = true;
    return true;
}

void mag_apply(float &mx, float &my, float &mz, const MagCal &cal) {
    if (!cal.valid) return;
    mx = (mx - cal.offset_x) * cal.scale_x;
    my = (my - cal.offset_y) * cal.scale_y;
    mz = (mz - cal.offset_z) * cal.scale_z;
}
