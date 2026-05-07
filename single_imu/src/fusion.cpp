#include "fusion.h"
#include "config.h"
#include <math.h>

// ── Active algorithm (runtime-switchable) ─────────────────────────────────────
static FusionAlgo s_algo = FUSION_MAHONY;

void fusion_set_algo(FusionAlgo algo) { s_algo = algo; }
FusionAlgo fusion_get_algo()          { return s_algo; }

static inline float inv_sqrt(float x) {
    return 1.0f / sqrtf(x);
}

void fusion_init(FusionState &state) {
    state.quat          = {1.0f, 0.0f, 0.0f, 0.0f};
    state.euler         = {0.0f, 0.0f, 0.0f};
    state.sample_count  = 0;
    state.converged     = false;
    state.mag_disturbed = false;
    state.integralFBx   = 0.0f;
    state.integralFBy   = 0.0f;
    state.integralFBz   = 0.0f;
}

// ══════════════════════════════════════════════════════════════════════════════
//  Madgwick AHRS
//  Gradient-descent correction.  No integral bias cancellation — relies on
//  gyro_calibrate() for bias removal.  Lower CPU, simpler math.
// ══════════════════════════════════════════════════════════════════════════════
static void update_madgwick(FusionState &state,
                             float ax, float ay, float az,
                             float gx, float gy, float gz,
                             float mx, float my, float mz,
                             bool  mag_valid,
                             float dt_s) {

    const float beta = state.converged ? MADGWICK_BETA_RUNNING
                                       : MADGWICK_BETA_CONVERGING;

    float q0 = state.quat.w, q1 = state.quat.x;
    float q2 = state.quat.y, q3 = state.quat.z;

    float recipNorm;
    float s0, s1, s2, s3;
    float qDot0, qDot1, qDot2, qDot3;

    // Rate of change from gyroscope
    qDot0 = 0.5f * (-q1*gx - q2*gy - q3*gz);
    qDot1 = 0.5f * ( q0*gx + q2*gz - q3*gy);
    qDot2 = 0.5f * ( q0*gy - q1*gz + q3*gx);
    qDot3 = 0.5f * ( q0*gz + q1*gy - q2*gx);

    // Normalise accelerometer
    recipNorm = inv_sqrt(ax*ax + ay*ay + az*az);
    if (!isfinite(recipNorm)) goto integrate_only;
    ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

    // Magnetic disturbance check
    state.mag_disturbed = false;
    if (mag_valid) {
        float mag_norm = sqrtf(mx*mx + my*my + mz*mz);
        float deviation = fabsf(mag_norm - MAG_FIELD_NOMINAL_UT) / MAG_FIELD_NOMINAL_UT;
        if (deviation > MAG_DISTURBANCE_FRAC) {
            mag_valid = false;
            state.mag_disturbed = true;
        }
    }

    if (mag_valid) {
        // 9-DOF gradient descent (accel + mag)
        recipNorm = inv_sqrt(mx*mx + my*my + mz*mz);
        if (!isfinite(recipNorm)) goto accel_only;
        mx *= recipNorm; my *= recipNorm; mz *= recipNorm;
        {
            float _2q0mx = 2.0f*q0*mx, _2q0my = 2.0f*q0*my, _2q0mz = 2.0f*q0*mz;
            float _2q1mx = 2.0f*q1*mx;
            float _2q0   = 2.0f*q0, _2q1 = 2.0f*q1, _2q2 = 2.0f*q2, _2q3 = 2.0f*q3;
            float _2q0q2 = 2.0f*q0*q2, _2q2q3 = 2.0f*q2*q3;
            float q0q0 = q0*q0, q0q1 = q0*q1, q0q2 = q0*q2, q0q3 = q0*q3;
            float q1q1 = q1*q1, q1q2 = q1*q2, q1q3 = q1*q3;
            float q2q2 = q2*q2, q2q3 = q2*q3, q3q3 = q3*q3;

            float hx = mx*(q0q0+q1q1-q2q2-q3q3) + 2.0f*my*(q1q2-q0q3) + 2.0f*mz*(q1q3+q0q2);
            float hy = 2.0f*mx*(q1q2+q0q3) + my*(q0q0-q1q1+q2q2-q3q3) + 2.0f*mz*(q2q3-q0q1);
            float _2bx = sqrtf(hx*hx + hy*hy);
            float _2bz = -2.0f*mx*(q1q3-q0q2) + 2.0f*my*(q2q3+q0q1) + mz*(q0q0-q1q1-q2q2+q3q3);
            float _4bx = 2.0f*_2bx, _4bz = 2.0f*_2bz;

            float fa0 = 2.0f*q1q3 - _2q0q2 - ax;
            float fa1 = _2q0*q1 + _2q2*q3  - ay;
            float fa2 = 1.0f - 2.0f*(q1q1+q2q2) - az;
            float fm0 = _2bx*(0.5f-q2q2-q3q3) + _2bz*(q1q3-q0q2) - mx;
            float fm1 = _2bx*(q1q2-q0q3)       + _2bz*(q0q1+q2q3) - my;
            float fm2 = _2bx*(q0q2+q1q3)        + _2bz*(0.5f-q1q1-q2q2) - mz;

            s0 = -_2q2*fa0 + _2q1*fa1
               + (-_2bz*q2)*fm0 + (-_2bx*q3+_2bz*q1)*fm1 + (_2bx*q2)*fm2;
            s1 =  _2q3*fa0 + _2q0*fa1 - 4.0f*q1*fa2
               + (_2bz*q3)*fm0 + (_2bx*q2+_2bz*q0)*fm1 + (_2bx*q3-_4bz*q1)*fm2;
            s2 = -_2q0*fa0 + _2q3*fa1 - 4.0f*q2*fa2
               + (-_4bx*q2-_2bz*q0)*fm0 + (_2bx*q1+_2bz*q3)*fm1 + (_2bx*q0-_4bz*q2)*fm2;
            s3 =  _2q1*fa0 + _2q2*fa1
               + (-_4bx*q3+_2bz*q1)*fm0 + (-_2bx*q0+_2bz*q2)*fm1 + (_2bx*q1)*fm2;
        }
        goto apply_gradient;
    }

accel_only:
    {
        // 6-DOF gradient descent (accel only)
        float _q1q1 = q1*q1, _q2q2 = q2*q2;
        s0 =  2.0f*q0*(2.0f*(q1*q3-q0*q2)-ax) - 2.0f*q2*(2.0f*(q0*q1+q2*q3)-ay) + (-4.0f*q0)*(1.0f-2.0f*(_q1q1+_q2q2)-az);
        s1 =  2.0f*q3*(2.0f*(q1*q3-q0*q2)-ax) + 2.0f*q1*(2.0f*(q0*q1+q2*q3)-ay) + (-4.0f*q1)*(1.0f-2.0f*(_q1q1+_q2q2)-az);
        s2 = -2.0f*q0*(2.0f*(q1*q3-q0*q2)-ax) + 2.0f*q3*(2.0f*(q0*q1+q2*q3)-ay) + (-4.0f*q2)*(1.0f-2.0f*(_q1q1+_q2q2)-az);
        s3 =  2.0f*q1*(2.0f*(q1*q3-q0*q2)-ax) + 2.0f*q2*(2.0f*(q0*q1+q2*q3)-ay);
    }

apply_gradient:
    {
        recipNorm = inv_sqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3);
        if (isfinite(recipNorm)) {
            qDot0 -= beta * s0 * recipNorm;
            qDot1 -= beta * s1 * recipNorm;
            qDot2 -= beta * s2 * recipNorm;
            qDot3 -= beta * s3 * recipNorm;
        }
    }

integrate_only:
    q0 += qDot0 * dt_s;
    q1 += qDot1 * dt_s;
    q2 += qDot2 * dt_s;
    q3 += qDot3 * dt_s;

    recipNorm = inv_sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if (!isfinite(recipNorm) || recipNorm > 1e4f) {
        state.quat        = {1.0f, 0.0f, 0.0f, 0.0f};
        state.converged   = false;
        state.sample_count = 0;
        return;
    }
    state.quat.w = q0 * recipNorm;
    state.quat.x = q1 * recipNorm;
    state.quat.y = q2 * recipNorm;
    state.quat.z = q3 * recipNorm;
}

// ══════════════════════════════════════════════════════════════════════════════
//  Mahony AHRS
//  PI complementary filter.  The integral term (Ki) accumulates the cross-
//  product error and feeds it back as a gyro bias correction — this means the
//  filter continuously trims out residual gyro bias even as temperature drifts,
//  without needing a separate calibration step.
//
//  Kp drives fast convergence; Ki corrects slow drift.
//  Two-Kp strategy mirrors the Madgwick two-beta approach.
// ══════════════════════════════════════════════════════════════════════════════
static void update_mahony(FusionState &state,
                           float ax, float ay, float az,
                           float gx, float gy, float gz,
                           float mx, float my, float mz,
                           bool  mag_valid,
                           float dt_s) {

    const float Kp = state.converged ? MAHONY_KP_RUNNING : MAHONY_KP_CONVERGING;
    const float Ki = MAHONY_KI;

    float q0 = state.quat.w, q1 = state.quat.x;
    float q2 = state.quat.y, q3 = state.quat.z;

    float recipNorm;
    float ex = 0.0f, ey = 0.0f, ez = 0.0f;  // error vector

    // Normalise accelerometer
    recipNorm = inv_sqrt(ax*ax + ay*ay + az*az);
    if (!isfinite(recipNorm)) goto integrate;
    ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

    // Magnetic disturbance check
    state.mag_disturbed = false;
    if (mag_valid) {
        float mag_norm = sqrtf(mx*mx + my*my + mz*mz);
        float deviation = fabsf(mag_norm - MAG_FIELD_NOMINAL_UT) / MAG_FIELD_NOMINAL_UT;
        if (deviation > MAG_DISTURBANCE_FRAC) {
            mag_valid = false;
            state.mag_disturbed = true;
        }
    }

    if (mag_valid) {
        // 9-DOF: use both accel and mag to compute error
        recipNorm = inv_sqrt(mx*mx + my*my + mz*mz);
        if (!isfinite(recipNorm)) goto accel_only_m;
        mx *= recipNorm; my *= recipNorm; mz *= recipNorm;

        // Reference direction of Earth's magnetic field (in body frame)
        float hx = 2.0f*(mx*(0.5f - q2*q2 - q3*q3) + my*(q1*q2 - q0*q3) + mz*(q1*q3 + q0*q2));
        float hy = 2.0f*(mx*(q1*q2 + q0*q3) + my*(0.5f - q1*q1 - q3*q3) + mz*(q2*q3 - q0*q1));
        float bx = sqrtf(hx*hx + hy*hy);
        float bz = 2.0f*(mx*(q1*q3 - q0*q2) + my*(q2*q3 + q0*q1) + mz*(0.5f - q1*q1 - q2*q2));

        // Estimated direction of gravity and magnetic field in body frame
        float vx = 2.0f*(q1*q3 - q0*q2);
        float vy = 2.0f*(q0*q1 + q2*q3);
        float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;
        float wx = 2.0f*bx*(0.5f - q2*q2 - q3*q3) + 2.0f*bz*(q1*q3 - q0*q2);
        float wy = 2.0f*bx*(q1*q2 - q0*q3)         + 2.0f*bz*(q0*q1 + q2*q3);
        float wz = 2.0f*bx*(q0*q2 + q1*q3)         + 2.0f*bz*(0.5f - q1*q1 - q2*q2);

        // Cross-product error between measured and estimated direction
        ex = (ay*vz - az*vy) + (my*wz - mz*wy);
        ey = (az*vx - ax*vz) + (mz*wx - mx*wz);
        ez = (ax*vy - ay*vx) + (mx*wy - my*wx);
        goto apply_correction;
    }

accel_only_m:
    {
        // 6-DOF: accel error only
        float vx = 2.0f*(q1*q3 - q0*q2);
        float vy = 2.0f*(q0*q1 + q2*q3);
        float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;
        ex = ay*vz - az*vy;
        ey = az*vx - ax*vz;
        ez = ax*vy - ay*vx;
    }

apply_correction:
    // Integral feedback (gyro bias correction)
    if (Ki > 0.0f) {
        state.integralFBx += Ki * ex * dt_s;
        state.integralFBy += Ki * ey * dt_s;
        state.integralFBz += Ki * ez * dt_s;
        gx += state.integralFBx;
        gy += state.integralFBy;
        gz += state.integralFBz;
    }
    // Proportional feedback
    gx += Kp * ex;
    gy += Kp * ey;
    gz += Kp * ez;

integrate:
    // Integrate rate of change
    q0 += (-q1*gx - q2*gy - q3*gz) * (0.5f * dt_s);
    q1 += ( q0*gx + q2*gz - q3*gy) * (0.5f * dt_s);
    q2 += ( q0*gy - q1*gz + q3*gx) * (0.5f * dt_s);
    q3 += ( q0*gz + q1*gy - q2*gx) * (0.5f * dt_s);

    recipNorm = inv_sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if (!isfinite(recipNorm) || recipNorm > 1e4f) {
        state.quat        = {1.0f, 0.0f, 0.0f, 0.0f};
        state.converged   = false;
        state.sample_count = 0;
        state.integralFBx = state.integralFBy = state.integralFBz = 0.0f;
        return;
    }
    state.quat.w = q0 * recipNorm;
    state.quat.x = q1 * recipNorm;
    state.quat.y = q2 * recipNorm;
    state.quat.z = q3 * recipNorm;
}

// ══════════════════════════════════════════════════════════════════════════════
//  Public dispatch
// ══════════════════════════════════════════════════════════════════════════════

void fusion_update(FusionState &state,
                   float ax, float ay, float az,
                   float gx, float gy, float gz,
                   float mx, float my, float mz,
                   bool  mag_valid,
                   float dt_s) {

    if (s_algo == FUSION_MAHONY) {
        update_mahony(state, ax, ay, az, gx, gy, gz, mx, my, mz, mag_valid, dt_s);
    } else {
        update_madgwick(state, ax, ay, az, gx, gy, gz, mx, my, mz, mag_valid, dt_s);
    }

    state.euler = quat_to_euler(state.quat);
    state.sample_count++;
    if (!state.converged && state.sample_count >= FUSION_CONVERGE_SAMPLES) {
        state.converged = true;
    }
}

// ══════════════════════════════════════════════════════════════════════════════
//  Shared helpers
// ══════════════════════════════════════════════════════════════════════════════

EulerAngles quat_to_euler(const Quaternion &q) {
    EulerAngles e;
    float sinr = 2.0f*(q.w*q.x + q.y*q.z);
    float cosr = 1.0f - 2.0f*(q.x*q.x + q.y*q.y);
    e.roll_deg = atan2f(sinr, cosr) * 57.2957795f;

    float sinp = 2.0f*(q.w*q.y - q.z*q.x);
    sinp = sinp >  1.0f ?  1.0f : (sinp < -1.0f ? -1.0f : sinp);
    e.pitch_deg = asinf(sinp) * 57.2957795f;

    float siny = 2.0f*(q.w*q.z + q.x*q.y);
    float cosy = 1.0f - 2.0f*(q.y*q.y + q.z*q.z);
    e.yaw_deg = atan2f(siny, cosy) * 57.2957795f;

    return e;
}

EulerAngles euler_relative(const Quaternion &q_ref, const Quaternion &q) {
    Quaternion q_rel;
    q_rel.w =  q_ref.w*q.w + q_ref.x*q.x + q_ref.y*q.y + q_ref.z*q.z;
    q_rel.x = -q_ref.x*q.w + q_ref.w*q.x - q_ref.z*q.y + q_ref.y*q.z;
    q_rel.y = -q_ref.y*q.w + q_ref.z*q.x + q_ref.w*q.y - q_ref.x*q.z;
    q_rel.z = -q_ref.z*q.w - q_ref.y*q.x + q_ref.x*q.y + q_ref.w*q.z;
    return quat_to_euler(q_rel);
}
