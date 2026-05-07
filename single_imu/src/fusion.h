#pragma once
#include <stdint.h>
#include <stdbool.h>

// ── Algorithm selection ───────────────────────────────────────────────────────
enum FusionAlgo {
    FUSION_MADGWICK = 0,  // gradient-descent, no integral bias correction
    FUSION_MAHONY   = 1,  // PI complementary filter, corrects gyro bias online
};

struct Quaternion {
    float w, x, y, z;
};

// ZYX (aerospace) Euler angles.
// roll  : rotation about X  (-180..+180 °)
// pitch : rotation about Y  (-90..+90 °)
// yaw   : rotation about Z  (-180..+180 °)  — mag-referenced heading
struct EulerAngles {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
};

struct FusionState {
    Quaternion  quat;           // normalised orientation quaternion
    EulerAngles euler;          // absolute Euler angles (ZYX)
    uint32_t    sample_count;   // total samples processed
    bool        converged;      // true once sample_count >= FUSION_CONVERGE_SAMPLES
    bool        mag_disturbed;  // true if last sample's mag norm was out of range
    // Mahony integral error accumulators (unused by Madgwick)
    float       integralFBx;
    float       integralFBy;
    float       integralFBz;
};

// Initialise to identity quaternion.  Call after imu_init() and gyro_calibrate().
void fusion_init(FusionState &state);

// Select algorithm — can be called at any time, takes effect on next update.
void fusion_set_algo(FusionAlgo algo);

// Returns the currently active algorithm.
FusionAlgo fusion_get_algo();

// Feed one calibrated 9-DOF sample.
//   ax/ay/az  : accel in g
//   gx/gy/gz  : gyro  in rad/s  (bias already subtracted)
//   mx/my/mz  : mag   in µT     (hard/soft iron already applied)
//   mag_valid : if false, runs 6-DOF (accel+gyro) for this step
//   dt_s      : actual measured sample interval in seconds
void fusion_update(FusionState &state,
                   float ax, float ay, float az,
                   float gx, float gy, float gz,
                   float mx, float my, float mz,
                   bool  mag_valid,
                   float dt_s);

// Convert quaternion to ZYX Euler angles (degrees).
EulerAngles quat_to_euler(const Quaternion &q);

// Compute the Euler angles of q relative to q_ref.
// q_rel = q_ref_conjugate ⊗ q
EulerAngles euler_relative(const Quaternion &q_ref, const Quaternion &q);
