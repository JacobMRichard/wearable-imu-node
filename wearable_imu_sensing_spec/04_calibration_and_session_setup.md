# 04 — Calibration and Session Setup
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [Overview: Three Calibration Layers](#2-overview-three-calibration-layers)
3. [Layer A: Sensor Calibration](#3-layer-a-sensor-calibration)
4. [Layer B: Mounting Alignment](#4-layer-b-mounting-alignment)
5. [Layer C: Session Calibration](#5-layer-c-session-calibration)
6. [Why Sensor Calibration, Mounting Alignment, and Session Calibration Must Not Be Merged](#6-why-sensor-calibration-mounting-alignment-and-session-calibration-must-not-be-merged)
7. [Chest-Centered Session Alignment and Its Role in Both Arms](#7-chest-centered-session-alignment-and-its-role-in-both-arms)
8. [Startup Behavior Before Session Calibration Is Complete](#8-startup-behavior-before-session-calibration-is-complete)
9. [Test Procedures](#9-test-procedures)
10. [Calibration Requirements Summary](#10-calibration-requirements-summary)

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

Calibration prepares the sensing layer to produce a correct and trustworthy output. Session calibration (T-pose) is the mechanism by which the Jetson learns to interpret each node's world-frame quaternion as body-segment motion.

---

## 1. Purpose and Scope

This document defines all calibration layers required for the wearable sensing subsystem. It separates the calibration problem into three distinct engineering concerns, defines the procedures and persistence rules for each, and specifies the startup behavior, validity states, and re-calibration triggers.

The three layers are:
- **Layer A (Sensor Calibration):** Corrects hardware errors intrinsic to the ICM-20948.
- **Layer B (Mounting Alignment):** Documents and verifies the physical orientation of each node on the body.
- **Layer C (Session Calibration):** Establishes the session-specific reference frame via T-pose.

These layers must be understood and managed independently. Merging them is a design error with concrete failure consequences (see Section 6).

---

## 2. Overview: Three Calibration Layers

| Property | Layer A: Sensor Cal | Layer B: Mounting Alignment | Layer C: Session Cal |
|---|---|---|---|
| **What it corrects** | ICM-20948 hardware errors | Node orientation on body (strap placement) | Combined sensor+mounting offset relative to canonical T-pose |
| **When established** | On bench, before deployment | During initial wearable setup; documented | Before every teleop session (T-pose) |
| **How often** | Infrequently; re-run if drift detected | Re-run if strap changes materially | Every session, mandatory |
| **Storage location** | Node NVS (`sensor_cal`) | Node NVS (`mounting_meta`); notes only | Jetson RAM only (never persisted) |
| **Persists across power cycle** | Yes | Yes (notes only) | No |
| **Persists across sessions** | Yes | Yes (notes only) | No |
| **Valid for multiple operators** | Yes (hardware-specific) | No (body-specific) | No (session-specific) |
| **Invalidated by** | Hardware replacement, observed drift, time/temperature | Remounting the node | Session end, power cycle, remounting |
| **Who performs it** | Engineer / technician | Engineer / operator | Operator (every session) |

---

## 3. Layer A: Sensor Calibration

### 3.1 Purpose

Sensor calibration removes systematic errors in the ICM-20948 output that are inherent to the specific physical sensor chip, its assembly, and its operating conditions. These errors exist regardless of how or where the node is mounted.

### 3.2 Gyro Bias Calibration

**Definition:** The gyroscope reports a non-zero angular velocity when the sensor is stationary. This offset (bias) is temperature-dependent and specific to each sensor.

**Calibration procedure:**
1. Place the node on a stable, vibration-free surface.
2. Allow the node to thermally stabilize for ≥ 5 minutes in the operating environment.
3. Record gyro output at 200 Hz for ≥ 30 seconds (6,000 samples per axis).
4. Compute bias estimate: `gyro_bias_axis = mean(gyro_output_axis)` over the collection period.
5. Verify: `std(gyro_output_axis)` < 3× ICM-20948 noise density (0.015 dps/√Hz × √200 Hz ≈ 0.21 dps) — indicates stationary condition.
6. Store `gyro_bias_x/y/z` in NVS `sensor_cal`.

**Correction applied in firmware:**
```c
gyro_cal[axis] = gyro_raw[axis] - gyro_bias[axis];
```

**Limits:**
- Acceptable bias magnitude: |gyro_bias| ≤ 5 dps (ICM-20948 typical initial bias ≤ 0.5 dps, but allow margin for aging and temperature)
- If measured bias > 5 dps, the sensor may be damaged. Do not deploy.

CAL-REQ-001: Gyro bias shall be collected at the expected operating temperature. A bias collected at room temperature (25°C) used at a different temperature will exhibit temperature-dependent residual error of approximately 0.05 dps/°C.

### 3.3 Accelerometer Offset and Scale Calibration

**Definition:** The accelerometer reports non-zero values along axes with zero applied acceleration, and may have scale factor errors (true 1g reports as 0.98g or 1.02g).

**Calibration procedure (6-position method):**
1. Orient the node with each of its 6 faces pointing up (6 positions: +X, -X, +Y, -Y, +Z, -Z).
2. At each position, collect 500 samples and compute the mean for each axis.
3. Using the 6-position set, solve for offset and scale:
   - `accel_offset[axis] = (mean_positive[axis] + mean_negative[axis]) / 2`
   - `accel_scale[axis] = g / ((mean_positive[axis] - mean_negative[axis]) / 2)`
   where `g = 9.80665 m/s²`.

**Correction applied in firmware:**
```c
accel_cal[axis] = (accel_raw[axis] - accel_offset[axis]) * accel_scale[axis];
```

**Limits:**
- Acceptable offset: |accel_offset| ≤ 0.05 g (ICM-20948 zero-g offset spec: ±40 mg typical)
- Acceptable scale deviation: |scale - 1.0| ≤ 0.02 (2%)

CAL-REQ-002: The 6-position calibration requires a precision fixture that holds the node within ±1° of each face orientation. This fixture must be fabricated before bench calibration.

### 3.4 Magnetometer Calibration

**Definition:** The magnetometer (AK09916) is affected by:
- **Hard iron:** Constant magnetic offset from nearby permanent magnets or magnetized materials on/near the node. Creates an offset in the measured field vector.
- **Soft iron:** Distortion of the field due to ferromagnetic materials near the sensor, causing scale and cross-coupling errors.

**Calibration procedure (ellipsoid fitting):**
1. Move the node through all orientations slowly and smoothly over ≥ 60 seconds, covering the full orientation sphere.
2. Collect raw magnetometer readings at 50 Hz (≥ 3,000 samples).
3. Fit an ellipsoid to the collected data cloud using a least-squares ellipsoid fitting algorithm.
4. Extract:
   - `mag_hard_iron`: center of the ellipsoid (3D offset)
   - `mag_soft_iron_matrix`: 3×3 matrix that transforms the ellipsoid to a unit sphere

**Correction applied in firmware:**
```c
mag_corrected = soft_iron_matrix * (mag_raw - hard_iron);
```

**Limits:**
- After correction, `||mag_corrected||` in any orientation should be within ±5% of the expected local field magnitude.
- Hard iron magnitude: values > 200 µT indicate a nearby strong magnet; investigate and remove before deployment.

CAL-REQ-003: Magnetometer calibration is environment-specific. A calibration performed in one room may not be valid in a room with different magnetic properties. If the operating environment changes significantly, magnetometer calibration shall be re-run.

CAL-REQ-004: Magnetometer calibration quality shall be assessed by computing the residual error after calibration correction. If the calibrated magnetometer norm varies by > 10% across orientations, the calibration is insufficient and must be re-run.

### 3.5 Sensor Calibration Persistence

CAL-REQ-005: Sensor calibration data shall be stored in the NVS `sensor_cal` structure with a CRC-32 checksum and a version field (see `01_node_hardware_architecture.md`, Section 7.1).

CAL-REQ-006: Sensor calibration data shall be validated on every boot. If validation fails (CRC error or version mismatch), the node shall:
- Set `CAL_SENSOR_INVALID` in status flags
- Use default (identity) corrections (zero bias, unit scale, zero hard iron, identity soft iron)
- Continue to boot and report its status, but mark orientation data as untrusted

CAL-REQ-007: Sensor calibration data shall be re-run and stored after:
- Node hardware replacement (new ICM-20948 or new PCB)
- Observed drift in fusion quality that persists after session calibration
- Routine re-calibration interval (recommended: every 6 months of operation)

CAL-REQ-008: When new sensor calibration data is written to NVS, the calibration timestamp shall be updated and a new CRC shall be computed. The old calibration data shall be overwritten (not appended).

---

## 4. Layer B: Mounting Alignment

### 4.1 Purpose

Mounting alignment documents the physical placement of each node on a specific body segment. It does not store a computed transform; it stores metadata (notes and validity flags) that help the operator and system verify that mounting is plausible and consistent.

### 4.2 What Mounting Alignment Documents

For each node, the mounting metadata (stored in NVS `mounting_meta`) records:
- Which body segment the node is assigned to
- Human-readable notes about strap placement (e.g., "3 cm from shoulder crease, arrow pointing toward elbow")
- The timestamp of the last documented mounting
- A validity flag indicating whether the node has been mounted and documented

### 4.3 What Constitutes a Remounting Change

A remounting change is defined as any change to the node's physical orientation relative to its body segment that causes the node frame to deviate by more than 5° (estimated) from the last documented mounting.

**Events that constitute a remounting change:**
- Removing and reattaching the strap
- Strap rotation or shift detected visually
- Node worn by a different operator
- Physical node repair/replacement

**Events that do NOT constitute a remounting change:**
- Session power-cycle without strap removal
- Minor strap tightening/loosening that does not rotate the node

CAL-REQ-009: When a remounting change occurs, the mounting_meta `mount_valid` flag shall be set to invalid by the operator/provisioning tool. The session calibration (T-pose) must be re-run at the next session. If the system detects that mounting_meta is marked invalid at session start, it shall warn the operator.

### 4.4 How Mounting Alignment Is Verified

Mounting alignment is NOT verified by the firmware automatically. It is verified by:
1. The operator visually inspecting node placement against mounting notes in `mounting_meta`
2. Running the session calibration and checking acceptance criteria (see Section 5.7)
3. Optionally running the mounting consistency acceptance test (see `10_validation_and_acceptance_test_plan.md`)

If session calibration produces a `T_session` that is far from the expected orientation (based on prior sessions for the same operator and strap placement), this may indicate a mounting error. The system shall warn but not automatically reject, as the operator may have intentionally changed mounting.

---

## 5. Layer C: Session Calibration

### 5.1 Why Session Calibration Is Required Every Session

Wearable nodes are remounted between sessions, and strap placement varies between donning events, operators, and environmental conditions. The session calibration (T-pose) is the mechanism by which the current-session mounting geometry is captured and used to normalize orientation output.

CAL-REQ-010: Session calibration (T-pose) is mandatory before every teleop session. The system shall not allow teleoperation data to be acted upon until all 7 nodes have valid session calibration status.

### 5.2 Default T-Pose Workflow

**Pre-conditions:**
- All 7 nodes powered on and communicating on their respective trunks
- All 7 nodes report sensor calibration valid (CAL_SENSOR_VALID)
- The Jetson is running and both trunks are in ACTIVE state
- No node is in FAULT state

**Workflow:**

| Step | Actor | Action |
|---|---|---|
| 1 | Operator | Dons all 7 nodes, verifies strap placement against mounting notes |
| 2 | Operator | Stands in T-pose: arms horizontal, elbows extended, wrists neutral, palms down |
| 3 | Operator/System | Presses "begin T-pose capture" (physical button, voice command, or software trigger — UX TBD) |
| 4 | Jetson | Begins polling all nodes at f_poll |
| 5 | Jetson | Waits for fusion settling time: 3 seconds (configurable; see CAL-REQ-011) |
| 6 | Jetson | Averages each node's quaternion over T_settle hold period (recommended: 2 seconds of data at 100 Hz = 200 quaternion samples per node) |
| 7 | Jetson | Computes `T_session[node]` = conjugate of averaged quaternion |
| 8 | Jetson | Applies acceptance criteria checks (Section 5.7) |
| 9 | Jetson | If all nodes pass: sets session_cal_valid = true for all nodes; transitions to STREAMING state |
| 10 | Jetson | If any node fails: reports specific failing node; operator corrects issue and repeats from step 1 |

### 5.3 What T-Pose Is Used For

T-pose defines:
- The **session zero reference** for each node: the orientation from which all subsequent angular changes are measured
- The **body reference frame**: what "arms straight out horizontal" means in sensor coordinates for this session
- The **acceptance gate**: if T-pose produces implausible results, the mounting is likely wrong

T-pose does NOT:
- Calibrate sensor hardware (sensor cal is a separate layer)
- Remove gyro drift (drift correction is handled by the fusion filter's gyro bias estimation over time, not by T-pose)
- Establish absolute world orientation (T-pose gives session-relative orientation only)

### 5.4 Fusion Settling Time

CAL-REQ-011: The Jetson shall wait a minimum of 3 seconds after the operator enters T-pose before beginning quaternion averaging. This allows:
- The Madgwick filter's accelerometer correction to stabilize after recent motion
- Any filter initialization transient to settle
- The operator to achieve a stable, still T-pose

CAL-REQ-012: The quaternion averaging window for T-pose capture shall be ≥ 1 second of data at the polling rate (≥ 100 samples at 100 Hz polling). The averaged quaternion shall use spherical linear interpolation (SLERP) mean or, for small angular spreads, the arithmetic mean of the `[w,x,y,z]` components followed by renormalization.

### 5.5 Operator Instructions (T-Pose Requirements)

T-pose is defined by body posture, not by sensor orientation. The operator achieves the correct body position; the system measures what the sensors report in that position.

The following instructions shall be communicated to the operator before each session:
1. Stand with feet shoulder-width apart, on a level surface.
2. Extend both arms straight out to the sides, parallel to the floor.
3. Straighten both elbows completely (0° flexion).
4. Hold wrists neutral — no flexion, extension, radial deviation, or ulnar deviation.
5. Face palms downward.
6. Look straight ahead (head neutral, spine erect).
7. Remain as still as possible for the duration of the settling and capture window (approximately 5–8 seconds total).
8. Do not lean, twist, or shift weight during capture.

**Failure modes from poor T-pose execution:**
- Elbow bent during capture → left and right forearm `T_session` will be offset from expected; joint angle at neutral pose will show non-zero
- Arms not fully horizontal → upper arm `T_session` will show pitch offset; all downstream arm motion will have a pitch bias
- Operator sways or rocks during capture → averaged quaternion will be noisy; acceptance criteria may reject, or session will have residual noise

### 5.6 Acceptance and Rejection Criteria

The Jetson shall evaluate the following criteria for each node's T-pose capture:

| Criterion | Metric | Threshold | Action if Failed |
|---|---|---|---|
| Fusion quality | Node fusion_quality flag | Must not be FAULT | Reject node; operator must investigate |
| Quaternion noise | Std deviation of quaternion vector during averaging window | ≤ 0.02 (normalized units) | Reject; operator was not still enough |
| Gyro magnitude during capture | RMS of gyro_cal over averaging window | ≤ 0.05 rad/s | Reject; too much motion |
| Accel norm validity | ||accel_cal|| during capture | 0.95g – 1.05g | Reject; sensor error or large vibration |
| Chest node symmetry | Chest quaternion pitch/roll vs expected (near-zero roll, near-zero pitch) | ≤ 10° deviation | Warning; operator may be leaning |
| Expected arm orientation | Upper arm quaternion gravity alignment vs horizontal | ≤ 15° from horizontal | Warning; arm not fully extended |

CAL-REQ-013: All 7 nodes must pass their individual acceptance criteria before session calibration is declared valid. Partial session calibration (some nodes valid, some invalid) shall not be accepted for teleoperation.

CAL-REQ-014: Failed session calibration shall produce a detailed report indicating which node failed and which criterion was violated. The system shall not proceed to STREAMING state.

### 5.7 What Happens If T-Pose Is Performed Badly

If acceptance criteria are failed:
- System remains in SESSION_CAL_PENDING state
- Operator is prompted to repeat the T-pose procedure
- No orientation data is provided to teleop consumers

If the operator repeats T-pose and fails again:
- After 3 consecutive failures, the system shall produce an extended diagnostic report
- Diagnostic report includes: per-node quaternion noise levels, per-node accel norm, gyro magnitude, and the specific failing criteria
- Operator is directed to check: mounting integrity, sensor calibration validity, and node health status

### 5.8 Re-Calibration Triggers During a Session

Session calibration may need to be repeated mid-session if any of the following occurs:
- A node reports `MOUNTING_SUSPECT` flag (rapid quaternion discontinuity suggesting strap slippage)
- A node exits and re-enters STREAMING state (power cycle or reset during session)
- The operator explicitly requests recalibration (e.g., after adjusting a strap)
- The Jetson detects an implausible kinematic state that may indicate mounting drift

CAL-REQ-015: A mid-session re-calibration shall require a full T-pose repeat for all 7 nodes. Partial re-calibration of individual nodes while other nodes remain streaming is not supported in phase 1 (too risky for kinematic consistency).

CAL-REQ-016: When mid-session recalibration is initiated, the Jetson shall immediately pause all teleop command output and set session_cal_valid = false until the new T-pose is completed and validated.

### 5.9 Session Calibration Status Flags

Each node and the system as a whole shall report the following session calibration status:

| Flag Name | Value | Meaning |
|---|---|---|
| `SESSION_CAL_PENDING` | 0x00 | T-pose not yet initiated this session |
| `SESSION_CAL_IN_PROGRESS` | 0x01 | T-pose capture in progress |
| `SESSION_CAL_VALID` | 0x02 | T-pose successfully completed; session reference valid |
| `SESSION_CAL_FAILED` | 0x03 | T-pose failed acceptance criteria |
| `SESSION_CAL_STALE` | 0x04 | T-pose was valid but a mid-session event has invalidated it |

The system-level session calibration status shall be `SESSION_CAL_VALID` only when all 7 nodes individually report `SESSION_CAL_VALID`. Any other combination shall be reported as system `SESSION_CAL_PENDING` or `SESSION_CAL_FAILED`.

---

## 6. Why Sensor Calibration, Mounting Alignment, and Session Calibration Must Not Be Merged

### 6.1 Different Problems, Different Requirements

| Aspect | Sensor Cal | Mounting | Session Cal |
|---|---|---|---|
| **Input** | Raw ADC counts from IMU at known physical stimuli | Physical strap placement documentation | Quaternion output during T-pose hold |
| **Noise floor** | IMU hardware noise | Human mounting variability | Human postural stability + IMU noise |
| **Time scale of validity** | Months | Days to weeks | Minutes to hours |
| **Required accuracy** | Hardware-level (0.01 dps bias residual) | Positional (5° visual check) | Pose-level (1–5° angular error in T-pose hold) |
| **Operator involved** | No (bench fixture) | Yes (strap placement) | Yes (T-pose hold) |

Merging any two of these into one calibration step means:
- The merged step must be re-performed whenever either layer changes
- The merged step's validity lifetime is the minimum of both layers' lifetimes (i.e., as short as session-level validity)
- The failure of one layer's calibration cannot be diagnosed without rerunning both

### 6.2 Concrete Failure Scenario: Merged Sensor+Session Cal

Suppose the team decides to skip separate sensor calibration and "just recalibrate every session" (T-pose absorbs gyro bias). Consequences:
- The T-pose is a ~3–5 second snapshot; gyro bias is best estimated over ≥ 30 seconds of stationary data. The T-pose hold would need to be 10× longer, increasing operator burden and fatigue.
- Accel scale calibration requires 6 distinct orientations (6-position method). This cannot be done while the operator is wearing the node.
- Magnetometer calibration requires rotating through all orientations; impossible while the operator stands in T-pose.
- Result: poor sensor calibration baked into the T-pose reference, producing persistent orientation error that grows with temperature changes and time.

---

## 7. Chest-Centered Session Alignment and Its Role in Both Arms

### 7.1 The Chest Node's Session Calibration Significance

The chest node's T-pose quaternion defines the body frame for the entire session. Specifically:
- `T_session[CHEST]` establishes the world-to-chest transform at T-pose
- This transform is the denominator in the chest-relative arm decomposition:
  ```
  q_arm_body_relative = T_session[CHEST] ⊗ q_arm_current ⊗ T_session[ARM]*
  ```
- An error in the chest T-pose capture propagates to all 6 arm segment interpretations

### 7.2 Chest Node T-Pose Acceptance Is Strictest

Because the chest node's T-pose error propagates to all arm segments, the acceptance criteria for the chest node shall be stricter than for arm nodes:

| Criterion | Arm Nodes | Chest Node |
|---|---|---|
| Quaternion noise (std dev) | ≤ 0.02 | ≤ 0.01 |
| Gyro magnitude during capture | ≤ 0.05 rad/s | ≤ 0.03 rad/s |
| Expected orientation vs. ideal | ≤ 15° | ≤ 10° |

CAL-REQ-017: If the chest node fails session calibration acceptance, the entire session calibration is rejected regardless of arm node status. An invalid chest reference makes all arm data unusable.

### 7.3 Both Arms Use Chest Session Reference

The chest node's `T_session[CHEST]` is:
- Stored in Jetson RAM
- Distributed to both the left-arm interpretation pipeline (fed from Trunk A data) and the right-arm interpretation pipeline (fed from Trunk B data)
- Applied dynamically during each teleop frame computation

The chest session reference is NOT re-sent from the chest node at every poll. It is computed once at T-pose time and held in Jetson RAM. However, the chest node continues to stream live quaternion data every poll, and the Jetson uses the live chest quaternion (after T_session normalization) for dynamic arm interpretation.

---

## 8. Startup Behavior Before Session Calibration Is Complete

CAL-REQ-018: From power-on to session calibration valid, the system shall operate under the following constraints:

| State | Allowed | Forbidden |
|---|---|---|
| Node fusion running | Yes | |
| Node RS-485 responding to polls | Yes | |
| Node sending orientation packets | Yes (marked SESSION_CAL_PENDING) | |
| Jetson receiving and logging packets | Yes | |
| Jetson providing orientation data to teleop consumer | No | |
| Teleop command generation | No | |
| Any actuator motion | No | |

CAL-REQ-019: Orientation packets transmitted during `SESSION_CAL_PENDING` state shall have the `SESSION_CAL_VALID` bit cleared in the status flags. The Jetson shall not pass these packets to the teleop consumer.

CAL-REQ-020: The Jetson shall display or log the session calibration status of each node in real time so the operator can monitor which nodes are ready and which are pending or failed.

---

## 9. Test Procedures

### 9.1 Sensor Calibration Repeatability Test

**Objective:** Verify that repeated sensor calibration runs produce consistent results.

**Procedure:**
1. Run gyro bias calibration 3 times in succession (30 seconds each) without moving the node between runs.
2. Compare bias vectors from all 3 runs.

**Pass criterion:** Max variation in bias estimate across runs ≤ 0.05 dps per axis.

### 9.2 Reboot Persistence Test

**Objective:** Verify sensor calibration survives power cycle.

**Procedure:**
1. Run complete sensor calibration on a node.
2. Power-cycle the node.
3. Read back calibration data from NVS.
4. Compare to pre-power-cycle values.

**Pass criterion:** All calibration values identical (bitwise match). CRC validation passes.

### 9.3 Remount Variance Test

**Objective:** Quantify session calibration variation across remounting events.

**Procedure:**
1. Mount a node (e.g., NODE_L_UPPER) on one operator.
2. Run T-pose session calibration. Record `T_session`.
3. Remove and remount the node (same strap position as close as possible).
4. Run T-pose session calibration again. Record `T_session`.
5. Repeat 5 times.
6. Compute angular difference between all `T_session` pairs.

**Pass criterion:** Angular difference (as quaternion angle) ≤ 5° for all remounting events under controlled conditions.

**Engineering note:** If variance exceeds 5°, investigate: strap design, enclosure rigidity, operator technique. Excessive remount variance means T-pose cannot reliably zero the system.

### 9.4 Failed Session Calibration Handling Test

**Objective:** Verify that failed session calibration prevents teleoperation.

**Procedure:**
1. Power on system; do not perform T-pose.
2. Attempt to initiate teleoperation from the Jetson side.
3. Verify that the system rejects teleoperation initiation.
4. Deliberately fail T-pose (move during capture).
5. Verify that system reports SESSION_CAL_FAILED and does not proceed.

**Pass criterion:** System never provides orientation data to teleop consumer without SESSION_CAL_VALID. System produces informative failure report.

---

## 10. Calibration Requirements Summary

| ID | Requirement | Layer | Priority |
|---|---|---|---|
| CAL-REQ-001 | Gyro bias collected at operating temperature | A | REQUIRED |
| CAL-REQ-002 | 6-position accel calibration requires precision fixture | A | REQUIRED |
| CAL-REQ-003 | Mag calibration is environment-specific; re-run if environment changes | A | REQUIRED |
| CAL-REQ-004 | Post-cal mag norm variation ≤ 10% accepted | A | REQUIRED |
| CAL-REQ-005 | Sensor cal stored in NVS with CRC-32 and version | A | REQUIRED |
| CAL-REQ-006 | Invalid sensor cal → CAL_SENSOR_INVALID flag + default corrections | A | REQUIRED |
| CAL-REQ-007 | Re-run sensor cal after hardware replacement or observed drift | A | REQUIRED |
| CAL-REQ-008 | New sensor cal overwrites old with updated timestamp | A | REQUIRED |
| CAL-REQ-009 | Remounting change invalidates mounting_meta.mount_valid | B | REQUIRED |
| CAL-REQ-010 | Session calibration (T-pose) mandatory before every teleop session | C | REQUIRED |
| CAL-REQ-011 | ≥ 3 second settling wait before T-pose quaternion averaging | C | REQUIRED |
| CAL-REQ-012 | T-pose averaging window ≥ 1 second at polling rate | C | REQUIRED |
| CAL-REQ-013 | All 7 nodes must pass acceptance before session valid | C | REQUIRED |
| CAL-REQ-014 | Failed session cal reports specific node and criterion | C | REQUIRED |
| CAL-REQ-015 | Mid-session recal requires full T-pose repeat | C | REQUIRED |
| CAL-REQ-016 | Mid-session recal immediately suspends teleop output | C | REQUIRED |
| CAL-REQ-017 | Chest node T-pose failure rejects entire session cal | C | REQUIRED |
| CAL-REQ-018 | Teleop forbidden before SESSION_CAL_VALID | C | REQUIRED |
| CAL-REQ-019 | Pre-session packets marked SESSION_CAL_PENDING | C | REQUIRED |
| CAL-REQ-020 | Jetson displays per-node session cal status in real time | C | REQUIRED |
