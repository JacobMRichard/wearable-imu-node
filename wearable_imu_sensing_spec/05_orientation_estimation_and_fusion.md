# 05 — Orientation Estimation and Fusion
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [Why Fused Orientation Is Required](#2-why-fused-orientation-is-required)
3. [Why Quaternion Is Required](#3-why-quaternion-is-required)
4. [Baseline Algorithm: Madgwick AHRS](#4-baseline-algorithm-madgwick-ahrs)
5. [Alternatives Analysis](#5-alternatives-analysis)
6. [Filter Inputs and Outputs](#6-filter-inputs-and-outputs)
7. [Tunable Parameters](#7-tunable-parameters)
8. [Startup Initialization Behavior](#8-startup-initialization-behavior)
9. [Magnetic Quality Handling and Degraded Fusion](#9-magnetic-quality-handling-and-degraded-fusion)
10. [Expected Drift Behavior](#10-expected-drift-behavior)
11. [Expected Settling Behavior](#11-expected-settling-behavior)
12. [Confidence and Quality Outputs](#12-confidence-and-quality-outputs)
13. [Primary Output Contract](#13-primary-output-contract)
14. [Optional Support and Debug Outputs](#14-optional-support-and-debug-outputs)
15. [Why the Node Estimates Body-Segment Orientation Instead of Joint Angles](#15-why-the-node-estimates-body-segment-orientation-instead-of-joint-angles)
16. [Why Magnetometer Data Is Useful but Dangerous Indoors](#16-why-magnetometer-data-is-useful-but-dangerous-indoors)
17. [How Chest-Relative Interpretation Is Deferred to the Jetson](#17-how-chest-relative-interpretation-is-deferred-to-the-jetson)
18. [Fusion Requirements Summary](#18-fusion-requirements-summary)

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

The orientation estimator produces this output. Everything in this document describes how.

---

## 1. Purpose and Scope

This document defines the orientation estimation subsystem running on each XIAO ESP32-C3 node. It specifies the fusion algorithm, its inputs, outputs, tunable parameters, startup behavior, degraded-mode behavior, and the rationale for the chosen approach.

The orientation estimator is the computational core of each wearable node. Its output — a unit quaternion representing body-segment orientation — is the primary data contract between the sensing layer and all downstream Jetson-side processing.

---

## 2. Why Fused Orientation Is Required

No single IMU sensor axis provides orientation by itself. Each sensor modality has a specific limitation:

| Sensor | Provides | Limitation |
|---|---|---|
| Gyroscope | Angular rate (dps) | Integration drift: bias accumulates over time. No absolute reference. A perfect gyro (no bias) would be perfect, but real gyros drift. |
| Accelerometer | Gravity direction (when stationary) | Cannot measure yaw (rotation about gravity axis). Noisy during dynamic motion (acceleration ≠ gravity). |
| Magnetometer | Heading direction (earth magnetic north) | Highly susceptible to local magnetic disturbances. Indoor environments have heterogeneous magnetic fields. |

Fusion combines all three modalities to produce an estimate that is:
- **Better than gyro alone:** Gyro drift is continuously corrected by gravity and magnetic reference.
- **Better than accel alone:** Dynamic motion is handled by the gyro; accel is used only as a correction signal.
- **Robust to magnetometer disturbance:** When the magnetometer is unreliable, the filter degrades gracefully to 6-axis (accel + gyro) mode, accepting yaw drift in exchange for stability.

FUSION-REQ-001: Each node shall run a continuous sensor fusion algorithm that combines at least accelerometer and gyroscope data (6-axis minimum) and optionally magnetometer data (9-axis when available and valid) to produce a quaternion orientation estimate.

---

## 3. Why Quaternion Is Required

Orientation can be represented as:
- **Euler angles** (roll, pitch, yaw)
- **Rotation matrix** (3×3)
- **Axis-angle** (axis vector + angle)
- **Quaternion** (4 floats, unit constrained)

Quaternion is the correct representation for this system for the following reasons:

| Property | Euler | Rotation Matrix | Quaternion |
|---|---|---|---|
| Singularity-free | No (gimbal lock at ±90° pitch) | Yes | Yes |
| Compact representation | 3 floats | 9 floats | 4 floats |
| Composition (multiply orientations) | Requires trig; order-dependent | 9×9 multiply | 16 multiplies, simple formula |
| Interpolation (SLERP) | Poor (nonlinear, singularity issues) | Complex | Excellent |
| Numerical drift | Accumulates quickly | Requires renormalization | Normalize 4 floats |
| Used by Madgwick natively | — | — | Yes |
| Downstream kinematic use | Problematic near singularities | Correct but large | Correct and compact |

Human arm motion during teleoperation routinely enters orientations that cause Euler angle gimbal lock (e.g., arm overhead at ±90° pitch). Euler angles are therefore an unacceptable primary representation for this system.

FUSION-REQ-002: Quaternion (Hamilton form, [w, x, y, z], unit constrained) shall be the primary and only orientation representation in all inter-system data contracts. Euler angles are permissible only as debug/visualization outputs and shall never be used in the RS-485 packet data contract or any internal computation that feeds downstream logic.

---

## 4. Baseline Algorithm: Madgwick AHRS

### 4.1 Selection Rationale

The Madgwick AHRS filter is the fusion algorithm for this system. It is not a recommendation — it is the phase-1 implementation target.

**Reasons:**
1. **Computationally efficient.** The Madgwick filter uses gradient descent optimization rather than a full Kalman covariance matrix. This is critical for the XIAO ESP32-C3's single-core RISC-V processor without hardware floating-point.
2. **Open source reference implementation.** The Madgwick AHRS C implementation (Sebastian Madgwick, 2010) is well-tested, well-understood, and in wide use.
3. **Both 6-axis and 9-axis modes.** The same filter architecture supports accel+gyro-only mode (6-axis) and accel+gyro+mag mode (9-axis). The node can switch between modes at runtime based on magnetometer quality without a filter restart.
4. **Single tunable parameter.** The `beta` parameter controls the trade-off between gyro integration and correction from accel/mag. This simplifies field tuning.
5. **Proven in wearable IMU applications.** Extensively validated in biomechanics and motion capture contexts similar to this application.

### 4.2 Algorithm Description

The Madgwick filter maintains a quaternion state `q` and updates it each cycle using:

```
q_dot = 0.5 × q ⊗ [0, ω_x, ω_y, ω_z]          // gyro integration term
      - β × ∇f                                    // gradient descent correction term
```

where:
- `ω` is the calibrated angular velocity vector from the gyroscope
- `β` (beta) is the algorithm gain parameter
- `∇f` is the gradient of the objective function (derived from accel + optional mag measurement)
- `⊗` is quaternion multiplication

**6-axis mode (accel + gyro):**
The objective function `f` minimizes the error between the estimated gravity direction and the accelerometer measurement. This corrects roll and pitch but not yaw (no absolute yaw reference).

**9-axis mode (accel + gyro + mag):**
The objective function `f` additionally minimizes the error between the estimated magnetic field direction and the magnetometer measurement. This corrects yaw as well.

**Integration step:**
```
q = q + q_dot × dt
q = normalize(q)
```

### 4.3 Implementation Notes

FUSION-REQ-003: The firmware shall use the Madgwick filter reference implementation (C) as the starting point, adapted to use the node's calibrated sensor inputs and node's local `dt`. The reference implementation assumes fixed `dt`; the firmware adaptation shall pass computed `dt` on each call.

FUSION-REQ-004: The quaternion state shall be normalized after every update. A non-unit quaternion is a filter error. If normalization input magnitude falls below a minimum threshold (e.g., |q| < 0.1), the filter state is considered corrupt; reinitialize from accelerometer tilt (see Section 8).

FUSION-REQ-005: The Madgwick filter shall be called once per IMU acquisition cycle (at `f_acq`). It shall not be called more frequently than `f_acq` (no value in calling with stale data).

---

## 5. Alternatives

Madgwick is the implementation target. If hardware profiling shows it cannot meet the ≤ 800 µs per-cycle budget on the ESP32-C3 at 200 Hz with 9-axis, **Mahony AHRS** is the fallback (lower CPU, two parameters). EKF and UKF are excluded — they require covariance propagation that exceeds the available CPU on a single-core RISC-V without hardware FP.

No alternative shall be chosen without profiling data from real hardware.

---

## 6. Filter Inputs and Outputs

### 6.1 Inputs (Per Update Cycle)

| Input | Symbol | Units | Source | Notes |
|---|---|---|---|---|
| Gyroscope (calibrated) | `ω [x,y,z]` | rad/s | ICM-20948, bias-corrected | Required every cycle |
| Accelerometer (calibrated) | `a [x,y,z]` | m/s² | ICM-20948, offset+scale corrected | Required every cycle |
| Magnetometer (calibrated) | `m [x,y,z]` | µT | AK09916, hard+soft iron corrected | Optional; used only if mag_valid flag set |
| Integration timestep | `dt` | seconds | Node local hardware timer | Captured per cycle; not nominal value |
| Previous quaternion state | `q_prev` | — | Filter internal state | Maintained between calls |
| Beta parameter | `β` | — | NVS node_config | Read at boot; configurable |

### 6.2 Outputs (Per Update Cycle)

**Primary output (required, transmitted):**

| Output | Symbol | Units | Type | Notes |
|---|---|---|---|---|
| Orientation quaternion | `q [w,x,y,z]` | — | float32 × 4 | Unit quaternion, F_world → F_sensor |
| Fusion mode | `fusion_mode` | enum | uint8 | 6-AXIS or 9-AXIS |

**Quality outputs (required, transmitted as status flags):**

| Flag | Condition |
|---|---|
| `FUSION_9AXIS` | Magnetometer is being used in current cycle |
| `FUSION_6AXIS` | Magnetometer excluded this cycle (quality or validity) |
| `QUATERNION_VALID` | Output quaternion passed post-fusion sanity checks |
| `QUATERNION_INVALID` | Output failed sanity check (NaN, Inf, non-unit) |
| `FILTER_INITIALIZING` | Filter has not yet settled; orientation estimate not reliable |
| `GYRO_SATURATED` | Gyro input exceeded FSR limit this cycle |
| `ACCEL_NORM_INVALID` | Accel norm outside [0.5g, 2.0g] range |
| `MAG_DISTURBANCE` | Magnetometer field norm deviates > threshold from expected |
| `MAG_INVALID` | Magnetometer data unavailable or corrupt |

---

## 7. Tunable Parameters

### 7.1 Beta (β)

**Definition:** Controls the rate at which the gradient descent correction draws the quaternion estimate toward the accel/mag reference, relative to the gyro integration rate.

| β value | Behavior | Trade-off |
|---|---|---|
| Low (0.01–0.05) | Trusts gyro more; slower correction from accel/mag | Lower steady-state noise; slower recovery from initialization or disturbance; more gyro drift during fast motion |
| Medium (0.05–0.1) | Balanced | Good general-purpose starting point |
| High (0.1–0.5) | Trusts accel/mag more; faster correction | More responsive but noisier output during dynamic motion |

**Recommended default:** β = 0.05 for arm motion tracking in teleoperation.

**Rationale for 0.05:** Arm motion in teleoperation is typically smooth (< 10 rad/s angular rate for most joints). A low β minimizes high-frequency noise without excessive gyro drift accumulation. During fast motions (e.g., rapid wrist rotation), a low β allows the gyro to dominate, which is correct behavior.

FUSION-REQ-006: β shall be configurable via NVS `node_config.fusion_beta`. The default value shall be β = 0.05. Overriding this value requires a node NVS update and restart; it is not adjustable at runtime in phase 1.

FUSION-REQ-007: A separate β value for the 9-axis (magnetometer-included) mode vs. 6-axis mode is not required in phase 1. The same β applies to both modes.

### 7.2 Accel Norm Validity Window

**Definition:** The range of accelerometer norm values considered valid for use as a gravity reference.

**Parameters:**
- `accel_norm_min`: 0.5g = 4.905 m/s² (default)
- `accel_norm_max`: 2.0g = 19.62 m/s² (default)

During fast motion, total acceleration can deviate significantly from 1g. The accel correction in the Madgwick filter assumes the measured acceleration approximates gravity. If the norm is outside the validity window, the accelerometer shall be excluded from the correction step for that cycle (gyro-only integration).

FUSION-REQ-008: When the accelerometer norm is outside [accel_norm_min, accel_norm_max], the filter shall perform a gyro-only integration step (no accel correction). This prevents dynamic acceleration from corrupting the tilt estimate. The `ACCEL_NORM_INVALID` flag shall be set.

### 7.3 Mag Validity Window

**Definition:** The range of magnetometer field norms considered valid.

**Parameters:**
- `mag_norm_expected`: determined at session calibration time from the local field (typical indoor value: 40–60 µT)
- `mag_norm_tolerance`: ±20% of expected (default)

FUSION-REQ-009: If the magnetometer norm deviates from `mag_norm_expected` by more than `mag_norm_tolerance`, the `MAG_DISTURBANCE` flag shall be set and the magnetometer shall be excluded from the fusion step for that cycle.

---

## 8. Startup Initialization Behavior

### 8.1 Problem

The Madgwick filter requires an initial quaternion state. Starting with identity `[1,0,0,0]` when the node is not in an identity orientation causes a large initial transient as the filter corrects the error. This transient can take several seconds to settle, depending on β.

### 8.2 Initialization Procedure

FUSION-REQ-010: At filter initialization (boot, or after a filter reset), the firmware shall initialize the quaternion state from the accelerometer reading rather than from identity:

```c
// Initialize quaternion from tilt (gravity direction)
// Compute roll and pitch from static accel reading
float ax = accel_cal[0], ay = accel_cal[1], az = accel_cal[2];
float roll  = atan2f(ay, az);
float pitch = atan2f(-ax, sqrtf(ay*ay + az*az));
// Yaw initialized to 0 (unknown at startup)
q = euler_to_quaternion(roll, pitch, 0.0f);
```

This gives the filter a near-correct tilt estimate immediately, reducing the settling transient from ~5–10 seconds to ~1–2 seconds.

FUSION-REQ-011: Until the filter has run for a minimum of `T_settle` seconds (recommended: 2 seconds at the target fusion rate), the `FILTER_INITIALIZING` flag shall be set. Packets transmitted during this window shall have `FILTER_INITIALIZING` set; the Jetson shall not use these packets for session calibration T-pose averaging.

### 8.3 Re-initialization Triggers

The filter shall be re-initialized (state reset + `FILTER_INITIALIZING` flag) when:
- Node boots or restarts
- Explicit recalibration command received from Jetson
- Quaternion state becomes invalid (NaN, Inf, non-unit — see FUSION-REQ-004)
- Node exits FAULT state and re-enters normal operation

---

## 9. Magnetic Quality Handling and Degraded Fusion

### 9.1 Magnetometer Validity Pipeline

At each cycle where magnetometer data is available (at `f_mag`), the following checks are performed before the data is passed to the fusion filter:

```
mag_raw available?
    No → MAG_INVALID; exclude from fusion
    Yes ↓
Apply hard/soft iron calibration
    → mag_cal
Compute norm: n = ||mag_cal||
Is n within [mag_norm_expected × (1 - tol), mag_norm_expected × (1 + tol)]?
    No → MAG_DISTURBANCE; exclude from fusion; increment disturbance counter
    Yes ↓
Disturbance counter = 0
Is mag_valid sustained for ≥ N_valid cycles?
    No → MAG_MARGINAL; use with caution (optional: still include in 9-axis)
    Yes → MAG_VALID; use in 9-axis fusion
```

### 9.2 Mode Switching Logic

| Condition | Fusion Mode | Yaw Behavior |
|---|---|---|
| Mag valid, norm in window, sustained | 9-AXIS | Yaw corrected by magnetometer; absolute heading maintained |
| Mag disturbance detected (single cycle) | 6-AXIS for that cycle | Gyro holds yaw for that cycle; mag excluded |
| Mag disturbance sustained ≥ N_sustained cycles | 6-AXIS mode | Yaw drifts at gyro bias rate; session calibration maintains relative yaw accuracy for short periods |
| Mag permanently unavailable | 6-AXIS | Yaw drifts; absolute heading lost |

FUSION-REQ-012: Switching between 6-axis and 9-axis mode shall not cause a quaternion discontinuity. The filter state is continuous; only the correction gradient changes. This is a property of the Madgwick architecture and shall be verified in acceptance testing.

FUSION-REQ-013: The magnetometer shall not be re-admitted to 9-axis fusion after a disturbance until it has produced valid readings for a sustained minimum period of `N_valid` consecutive magnetometer cycles. Recommended `N_valid` = 10 cycles at 50 Hz = 200 ms.

FUSION-REQ-014: The fusion mode (6-AXIS or 9-AXIS) shall be reported in every outbound packet. The Jetson shall log mode transitions and use this information to assess orientation quality over time.

---

## 10. Expected Drift Behavior

### 10.1 In 9-Axis Mode

- **Roll/Pitch drift:** Near zero. Gravity reference provides continuous correction. Typical steady-state roll/pitch drift < 0.5°/hour in benign environments.
- **Yaw drift:** Depends on magnetometer quality. In a stable magnetic environment, yaw drift < 1°/hour. In a disturbed environment (uneven correction), yaw drift depends on disturbance duration and β.

### 10.2 In 6-Axis Mode (Accel + Gyro Only)

- **Roll/Pitch drift:** Near zero. Gravity reference provides continuous correction.
- **Yaw drift:** Driven by gyro bias (after bias calibration). Residual bias after calibration: ~0.05 dps typical. Over 10 minutes: ~0.05 × 600 = 30° drift. Over 1 hour: ~180°.

**Implication:** In 6-axis mode, absolute yaw becomes unreliable after several minutes. For teleoperation purposes, yaw is typically less critical than roll/pitch (most arm movements are pitch/roll dominant), but this must be explicitly understood by the system designers.

**Mitigation in 6-axis mode:** Session calibration (T-pose) resets the yaw reference at session start. The Jetson may optionally detect large yaw drift and trigger recalibration. Long-session yaw drift in 6-axis mode is a known limitation.

### 10.3 Chest Node Drift

The chest node's yaw drift in 6-axis mode is particularly significant because it propagates to all arm segment body-relative orientations. A 30° yaw drift on the chest node over 10 minutes would appear as a 30° bias on all arm body-relative orientations. Magnetometer quality for the chest node is therefore more critical than for arm nodes.

---

## 11. Expected Settling Behavior

| Condition | Settling Time | Notes |
|---|---|---|
| Cold start (identity init) with β = 0.05 | 5–10 seconds | Not recommended; use tilt init instead |
| Cold start (tilt init) with β = 0.05 | 1–3 seconds | Recommended procedure |
| After large sudden rotation | < 0.5 seconds | Gyro dominates during motion; fast response |
| After filter re-initialization mid-session | 1–3 seconds (tilt init) | `FILTER_INITIALIZING` flag set during this period |

FUSION-REQ-015: The `FILTER_INITIALIZING` flag shall remain set for the greater of: (a) `T_settle` seconds from initialization, or (b) until the quaternion angular difference between consecutive cycles falls below 0.01 radians (approximately 0.6°) for 100 consecutive cycles. This dual criterion prevents early clearing if the filter is still settling from a large initial error.

---

## 12. Confidence and Quality Outputs

The fusion subsystem shall produce the following quality metrics that are included in the outbound packet:

| Metric | Type | Description |
|---|---|---|
| `fusion_mode` | uint8 enum | 0 = 6-AXIS, 1 = 9-AXIS |
| `quaternion_valid` | bit flag | Output quaternion passed normalization and NaN checks |
| `filter_initializing` | bit flag | Filter has not yet settled |
| `accel_norm_invalid_count` | uint8 | Count of accel-excluded cycles in last 100 acquisitions |
| `mag_disturbance_count` | uint8 | Count of mag-disturbance cycles in last 100 mag acquisitions |
| `gyro_saturated` | bit flag | Any gyro axis hit FSR limit this cycle |

These metrics allow the Jetson to:
- Distinguish "orientation data from an excellent 9-axis estimate" from "orientation data from a drifting 6-axis estimate"
- Detect nodes with persistent magnetic disturbance (e.g., a node near a motor)
- Detect nodes with consistent gyro saturation (operator making extreme motions)

---

## 13. Primary Output Contract

The primary output of the fusion subsystem, and the sensing layer's primary contract to the Jetson, is:

```
q_output = [w, x, y, z]  (unit quaternion, float32 × 4)

Semantics: rotation from F_world to F_sensor at the time of the generating IMU sample.
Convention: Hamilton, passive/alias, right-handed, Z-up world.
Constraint: |q_output| = 1.0 (enforced by normalization after each filter update).
```

This quaternion, combined with the node's session calibration transform `T_session` (held on the Jetson), produces the body-segment orientation in session-relative coordinates:

```
q_segment_body_relative = T_session[node] ⊗ q_output
```

The Jetson then uses the chest node's transformed quaternion to compute arm orientations relative to the body trunk.

FUSION-REQ-016: The primary output quaternion shall be the last Madgwick filter output at the time of RS-485 packet transmission. The fusion filter shall not average or smooth the output quaternion beyond what the Madgwick algorithm already provides. Additional smoothing would introduce latency.

---

## 14. Optional Support and Debug Outputs

The following are optional fields in the RS-485 packet (see `08_packet_protocol_and_data_contract.md`):

| Field | Purpose | Included by default | Notes |
|---|---|---|---|
| `gyro_xyz` | Calibrated angular velocity | Yes (required in phase 1) | Used by Jetson for angular velocity computation; also useful for sanity checking |
| `accel_xyz` | Calibrated acceleration | Recommended | Useful for Jetson-side dynamic compensation, logging |
| `mag_xyz` | Calibrated magnetometer | Optional | Useful for disturbance diagnostics; increases packet size |
| `euler_rpy` | Roll, pitch, yaw from quaternion | Debug only | NEVER transmitted in primary data contract; may be computed on Jetson for visualization |
| `temperature_c` | IMU internal temperature | Optional | Useful for gyro temperature-compensation diagnostics |

FUSION-REQ-017: Euler angles shall never be transmitted in the primary RS-485 packet data contract. If Euler angles are needed for a debug interface (e.g., USB serial diagnostic output), they shall be computed on the Jetson from the received quaternion, not transmitted from the node.

---

## 15. Why the Node Estimates Body-Segment Orientation Instead of Joint Angles

A joint angle describes the relative orientation between two adjacent body segments. For example, the elbow flexion angle is the angle between the upper arm segment and the forearm segment.

Computing joint angles requires:
1. The orientation of both adjacent segments at the same time
2. Knowledge of the anatomical joint model (which axes are relevant)
3. A defined zero reference (typically T-pose)

Nodes estimate **segment orientation** (not joint angles) because:
- Each node only has access to its own IMU. It has no direct knowledge of adjacent segment orientation.
- Joint angle computation requires data from at least two nodes, which requires cross-node data.
- Cross-node data is only available on the Jetson after packet receipt from both nodes.
- The anatomical joint model is a Jetson-side concern (phase 2).
- Segment orientation is the correct, maximally general contract: all downstream computations (joint angles, IK, teleop mapping) are derivable from segment orientations.

FUSION-REQ-018: Node firmware shall produce body-segment orientation quaternions only. Joint angle computation is explicitly out of scope for node firmware.

---

## 16. Why Magnetometer Data Is Useful but Dangerous Indoors

**Useful:** The magnetometer provides the only absolute yaw (heading) reference for the fusion filter. Without it, yaw drifts at the gyro bias rate. For long sessions or applications requiring consistent absolute heading, the magnetometer is essential.

**Dangerous indoors because:**
1. **Structural steel** in buildings creates large, spatially varying deviations from the earth's magnetic field. These deviations can reach 10°–30° of heading error and vary by position in the room.
2. **Electrical equipment** (motors, power supplies, transformers) creates strong local magnetic fields. A node on a forearm passing near a motor will see a sudden large magnetic disturbance.
3. **Ferromagnetic materials in clothing** (belt buckles, zippers, underwire) can create hard-iron disturbances that shift during body motion.
4. **The robot itself** (steel structure, actuators, cables carrying current) is a major disturbance source. In teleoperation, the operator is likely near the robot, making magnetometer data highly suspect.

**Mitigation:**
- Use 9-axis mode when magnetic environment is stable; fall back to 6-axis mode when disturbance is detected.
- Apply magnetometer disturbance detection (Section 9.1) aggressively.
- For purely relative arm-to-chest orientation computation, magnetometer accuracy is less critical than for absolute heading. The chest-relative decomposition cancels common-mode magnetic errors if all nodes experience similar disturbance.

**Design position:** The magnetometer is used opportunistically in 9-axis mode but the system must function acceptably in 6-axis mode for the expected duration of a teleoperation session (30–60 minutes) with manageable yaw drift.

---

## 17. How Chest-Relative Interpretation Is Deferred to the Jetson

The Madgwick filter on each node produces orientation relative to the world frame at the time the node's fusion filter was initialized. This is NOT a chest-relative orientation.

To compute chest-relative arm orientation:

**Step 1 (at session T-pose):** Jetson captures `T_session[CHEST]` and `T_session[ARM]` for each node.

**Step 2 (at each teleop frame):** Jetson receives `q_chest_current` and `q_arm_current` from both trunks.

**Step 3 (Jetson computation):**
```
q_arm_session_relative = T_session[ARM] ⊗ q_arm_current
q_chest_session_relative = T_session[CHEST] ⊗ q_chest_current
q_arm_chest_relative = q_chest_session_relative* ⊗ q_arm_session_relative
```

where `*` denotes quaternion conjugate.

This computation happens entirely on the Jetson. The node firmware has no role in it and has no awareness that it will happen. The node's job is simply to produce accurate, timely, well-annotated quaternion output.

FUSION-REQ-019: Node firmware shall not attempt to perform chest-relative decomposition or any cross-node orientation computation. These computations are Jetson-side responsibilities.

---

## 18. Fusion Requirements Summary

| ID | Requirement | Priority |
|---|---|---|
| FUSION-REQ-001 | 6-axis fusion (accel+gyro) minimum; 9-axis when mag valid | REQUIRED |
| FUSION-REQ-002 | Quaternion [w,x,y,z] is the only primary orientation format | REQUIRED |
| FUSION-REQ-003 | Madgwick reference implementation as starting point | REQUIRED |
| FUSION-REQ-004 | Quaternion normalized after every update; corrupt state → reinitialize | REQUIRED |
| FUSION-REQ-005 | Filter called once per IMU acquisition cycle | REQUIRED |
| FUSION-REQ-006 | β configurable via NVS; default 0.05 | REQUIRED |
| FUSION-REQ-007 | Single β for both 6-axis and 9-axis modes (phase 1) | REQUIRED |
| FUSION-REQ-008 | Accel excluded from correction when norm outside [0.5g, 2.0g] | REQUIRED |
| FUSION-REQ-009 | Mag excluded when norm deviates > mag_norm_tolerance from expected | REQUIRED |
| FUSION-REQ-010 | Filter initialized from tilt (accel gravity vector), not identity | REQUIRED |
| FUSION-REQ-011 | FILTER_INITIALIZING flag set for T_settle seconds post-init | REQUIRED |
| FUSION-REQ-012 | 6/9-axis mode switching shall not cause quaternion discontinuity | REQUIRED |
| FUSION-REQ-013 | Mag not re-admitted to 9-axis until N_valid consecutive valid cycles | REQUIRED |
| FUSION-REQ-014 | Fusion mode (6/9-axis) reported in every packet | REQUIRED |
| FUSION-REQ-015 | FILTER_INITIALIZING cleared only after settling criterion met | REQUIRED |
| FUSION-REQ-016 | Output quaternion is the last filter output; no additional smoothing | REQUIRED |
| FUSION-REQ-017 | Euler angles never transmitted in RS-485 packet contract | REQUIRED |
| FUSION-REQ-018 | Node firmware does not compute joint angles | REQUIRED |
| FUSION-REQ-019 | Node firmware does not perform chest-relative decomposition | REQUIRED |
