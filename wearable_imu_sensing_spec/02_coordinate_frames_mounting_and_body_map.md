# 02 — Coordinate Frames, Mounting, and Body Map
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [Critical Warning: Frame Ambiguity](#2-critical-warning-frame-ambiguity)
3. [Frame Definitions](#3-frame-definitions)
4. [Quaternion and Handedness Convention](#4-quaternion-and-handedness-convention)
5. [Seven-Node Body Placement Table](#5-seven-node-body-placement-table)
6. [Per-Node Mounting Transform Concept](#6-per-node-mounting-transform-concept)
7. [Session Alignment Transform Concept](#7-session-alignment-transform-concept)
8. [T-Pose Alignment Overview](#8-t-pose-alignment-overview)
9. [Why Mounting Alignment and Sensor Calibration Are Different Problems](#9-why-mounting-alignment-and-sensor-calibration-are-different-problems)
10. [Chest as Reference Frame Origin](#10-chest-as-reference-frame-origin)
11. [Acceptance Tests](#11-acceptance-tests)
12. [Open Questions](#12-open-questions)

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

The frames defined in this document describe how that world-referenced quaternion relates to body segments, and how the Jetson must interpret it.

---

## 1. Purpose and Scope

This document defines all coordinate frames used in the wearable sensing subsystem, the convention for quaternion representation, the body map for all 7 sensor nodes, and the relationship between sensor-level frames and body-segment-level frames. It establishes the frame vocabulary that all firmware, Jetson-side software, and downstream kinematic code must use consistently.

**Frame errors are silent and catastrophic.** A frame inconsistency does not generate an error message. It generates plausible-looking but wrong robot motion. All downstream specifications must reference the conventions in this document.

---

## 2. Critical Warning: Frame Ambiguity

> **FRAME-WARN-001:** Frame ambiguity is one of the highest-risk failure modes in this system. An IMU sensor mounted with any axis swapped or inverted will produce quaternion estimates that appear internally consistent but are semantically incorrect relative to the body segment they represent. Such an error will cause incorrect robot motion and may cause unsafe robot behavior. Every frame definition, every axis assignment, and every mounting orientation in this document must be explicitly verified during the acceptance test procedure defined in `10_validation_and_acceptance_test_plan.md`. No assumption about frame assignment should be carried forward without physical verification.

---

## 3. Frame Definitions

### 3.1 Sensor Frame (`F_sensor`)

**Definition:** The coordinate frame fixed to the ICM-20948 die, as defined by the ICM-20948 datasheet.

**Axes (per ICM-20948 datasheet, Figure 1):**
- `+X_sensor`: right side of IC when viewed from above (pin 1 at top-left)
- `+Y_sensor`: top side of IC when viewed from above
- `+Z_sensor`: out of the top surface of the IC

**Properties:**
- Fixed relative to the ICM-20948 package
- Does not change with mounting
- Defined at the silicon level; cannot be modified by software

**Usage:** Raw sensor data (accel, gyro, mag) is expressed in `F_sensor`. No interpretation of these axes as body motion is valid without the mounting transform `T_mount`.

### 3.2 Node Frame (`F_node`)

**Definition:** The coordinate frame fixed to the node enclosure. This is the frame that the integrator physically handles and the operator sees.

**Axes:**
- `+X_node`: defined by a physical mark on the node enclosure (e.g., arrow, label)
- `+Y_node`: perpendicular to X, in the plane of the enclosure face that contacts the body strap
- `+Z_node`: normal to the body-contact face, pointing away from body when worn correctly

**Properties:**
- Fixed relative to the node enclosure
- The relationship `T_sensor_to_node` (rotation from sensor frame to node frame) is fixed at assembly time by the PCB layout. It is a rigid rotation determined by how the ICM-20948 is placed on the PCB relative to the enclosure markings.
- `T_sensor_to_node` must be documented and stored for each node type.

**Critical:** `F_node` and `F_sensor` are generally not aligned. The ICM-20948 may be placed on the PCB at 0°, 90°, 180°, or 270° rotation relative to the enclosure reference mark. This must be explicitly documented.

### 3.3 Segment Frame (`F_segment`)

**Definition:** The idealized coordinate frame of the human body segment to which the node is attached.

**Axes (for all body segments, using ISB/anatomical convention):**

For limb segments (upper arm, forearm, wrist):
- `+X_segment`: medial-lateral axis (positive toward operator's right when in T-pose reference)
- `+Y_segment`: superior-inferior axis (positive toward superior/head direction along segment)
- `+Z_segment`: anterior-posterior axis (positive toward anterior/front)

For the chest segment:
- `+X_segment`: medial-lateral (positive toward operator's right)
- `+Y_segment`: superior-inferior (positive toward head)
- `+Z_segment`: anterior-posterior (positive toward anterior/front)

**Properties:**
- `F_segment` is defined relative to the teleoperator body frame when in canonical T-pose
- The relationship from node frame to segment frame is the **mounting transform** `T_mount`, which must be established via session calibration (T-pose)
- `F_segment` is the frame in which body motion is interpreted

FRAME-REQ-001: All orientation quaternions produced by each node and transmitted over RS-485 shall be expressed as the rotation from an initial inertial reference frame (world frame at session calibration time) to `F_segment` at the time of measurement. The mounting transform shall be applied by the Jetson, not by the node firmware.

FRAME-REC-001: An alternative architecture where the node applies the mounting transform locally before transmitting is acceptable if explicitly documented, but the primary recommendation is Jetson-side mounting transform application for flexibility.

### 3.4 Chest/Reference Frame (`F_chest`)

**Definition:** The body reference frame anchored to the chest node. This is the "body coordinate system" of the teleoperator for the purposes of arm interpretation.

**When defined:** `F_chest` is defined at session calibration time (T-pose). The chest node's orientation at T-pose defines the mapping from world frame to `F_chest`.

**Role:** All arm segment orientations are ultimately interpreted relative to `F_chest`, not relative to the absolute world frame. This accounts for torso rotation and lean during teleoperation.

**Properties:**
- Dynamically updated: `F_chest` tracks the current chest orientation
- Provides the reference from which all `q_chest_to_segment` orientations are computed on the Jetson
- Both left arm and right arm depend on the current `F_chest`

FRAME-REQ-002: `F_chest` shall be defined by the chest node (NODE_CHEST) and made available to both left arm and right arm interpretation pipelines by the Jetson. The Jetson shall cache the most recent valid `F_chest` and propagate it to all arm consumers.

### 3.5 Teleoperator Body Frame (`F_body`)

**Definition:** A fixed reference frame anchored to the teleoperator's body in its canonical T-pose position.

**Properties:**
- Defined once at session calibration
- Does not track dynamic body motion
- Used as the zero-reference for session calibration

**Axes:**
- `+X_body`: operator's right (positive lateral toward right arm)
- `+Y_body`: operator's superior (positive toward head)
- `+Z_body`: operator's anterior (positive toward front of body)

This is a right-handed coordinate system consistent with standard anatomical conventions.

### 3.6 World Frame (`F_world`)

**Definition:** The inertial reference frame in which the IMU fusion filter computes absolute orientation. This is the frame in which gravity defines `+Z_down` (or `-Z` depending on filter convention — see Section 4).

**Properties:**
- `F_world` is the reference frame of the Madgwick filter output
- At session calibration (T-pose), the relationship `F_body` → `F_world` is established
- Between calibration events, `F_world` drifts slowly due to gyro integration error and magnetic disturbance

FRAME-REQ-003: All orientation quaternions from the fusion filter shall be expressed as: rotation from `F_world` to `F_segment`. That is: given a vector expressed in segment frame, the quaternion rotates it to world frame (using the passive/alias convention — see Section 4).

### 3.7 Future Robot Frame (`F_robot`) — Placeholder

**Definition:** The coordinate frame of the robot's trunk or base. Defined for reference only; not used in this phase.

**Note:** The mapping from `F_chest` to `F_robot` is a phase-2 concern. The sensing layer delivers orientation in `F_world` (relative to session calibration reference). Phase-2 teleop mapping applies the `F_body` → `F_robot` transform.

---

## 4. Quaternion and Handedness Convention

### 4.1 Quaternion Form

All quaternions in this system use the Hamilton convention:

```
q = w + xi + yj + zk
```

where `w` is the scalar part and `x`, `y`, `z` are the vector parts.

**Transmitted form:** `[w, x, y, z]` as four IEEE 754 single-precision floats.

**Unit quaternion constraint:** All orientation quaternions satisfy `|q| = 1.0` (unit quaternion). The firmware shall normalize quaternion output before transmission. A non-unit quaternion in the packet is a fault condition.

### 4.2 Rotation Convention

**Passive (alias) convention adopted:** A quaternion `q` represents the rotation that transforms a vector expressed in `F_segment` coordinates to a vector expressed in `F_world` coordinates. Equivalently, `q` is the orientation of the segment frame relative to the world frame.

```
v_world = q ⊗ v_segment ⊗ q*
```

where `⊗` is quaternion multiplication and `q*` is the conjugate.

**Rationale:** This is the convention used by the Madgwick filter reference implementation. Consistency with the filter convention avoids a sign error that is one of the most common and hardest-to-debug frame errors.

FRAME-REQ-004: The quaternion convention (Hamilton, passive/alias, `[w,x,y,z]` order) shall be explicitly tested during acceptance testing by verifying known physical rotations produce expected quaternion values. See Section 11.

### 4.3 Handedness

All coordinate frames are right-handed. No left-handed frames are used anywhere in this system.

**Right-hand rule for rotation sign convention:** Positive rotation about any axis follows the right-hand rule: fingers curl in the direction of positive rotation when the right thumb points along the positive axis.

### 4.4 Gravity Convention

The Madgwick filter assumes gravity points in the `+Z` direction of the world frame (i.e., the world frame Z-up convention). The accelerometer measures specific force, which points upward when the sensor is stationary:

```
a_measured (static) = [0, 0, +g]  in F_world when sensor is flat and upright
```

FRAME-REQ-005: The firmware shall configure the Madgwick filter to use the Z-up world convention. This must be explicitly verified against the ICM-20948 output during bench testing.

---

## 5. Seven-Node Body Placement Table

| Node ID | Logical Name | Physical Location | Trunk | Segment Represented | Intended Positive X_seg | Intended Positive Y_seg | Intended Positive Z_seg | Mounting Notes | Session Cal Notes | Downstream Dependencies |
|---|---|---|---|---|---|---|---|---|---|---|
| 0x00 | NODE_CHEST | Sternum, centered, midchest | Trunk B | Chest / torso reference | Operator's right | Toward head (superior) | Anterior (toward front) | Mounted flat against sternum; strap around torso. ICM-20948 reference mark faces up. | T-pose: operator stands upright, arms at sides or in T-pose position. Chest node defines session zero reference. | All 6 other nodes depend on chest orientation for body-relative interpretation |
| 0x01 | NODE_L_UPPER | Left upper arm, lateral surface | Trunk A | Left upper arm | Posterior direction | Proximal (toward shoulder) | Inferior (toward elbow) | Strap around upper arm, centered between shoulder and elbow. Node reference mark faces proximally. | T-pose: arm extended horizontally. | NODE_CHEST (for body-relative extraction) |
| 0x02 | NODE_L_FORE | Left forearm, dorsal surface | Trunk A | Left forearm | Ulnar (pinky side) | Proximal (toward elbow) | Dorsal (back of forearm) | Strap around forearm, centered. Node reference mark faces proximally. | T-pose: forearm extended, wrist neutral. | NODE_CHEST, NODE_L_UPPER |
| 0x03 | NODE_L_WRIST | Left wrist/hand, dorsal | Trunk A | Left wrist / hand | Ulnar | Proximal (toward forearm) | Dorsal | Strap over dorsum of hand or wrist. | T-pose: hand flat, fingers extended. | NODE_CHEST, NODE_L_UPPER, NODE_L_FORE |
| 0x04 | NODE_R_UPPER | Right upper arm, lateral surface | Trunk B | Right upper arm | Anterior direction | Proximal (toward shoulder) | Superior | Strap around upper arm. | T-pose: arm extended horizontally. | NODE_CHEST |
| 0x05 | NODE_R_FORE | Right forearm, dorsal surface | Trunk B | Right forearm | Radial (thumb side) | Proximal (toward elbow) | Dorsal | Strap around forearm, centered. | T-pose: forearm extended, wrist neutral. | NODE_CHEST, NODE_R_UPPER |
| 0x06 | NODE_R_WRIST | Right wrist/hand, dorsal | Trunk B | Right wrist / hand | Radial | Proximal (toward forearm) | Dorsal | Strap over dorsum of hand. | T-pose: hand flat, fingers extended. | NODE_CHEST, NODE_R_UPPER, NODE_R_FORE |

**Table notes:**
- "Intended Positive" axes describe the desired axis direction in `F_segment` when the human is in canonical T-pose. These must be achieved via the mounting transform and session calibration procedure.
- The mounting notes are guidelines for the operator; exact axis alignment is confirmed by the acceptance test procedure.
- All dependency arrows eventually trace back to NODE_CHEST.

FRAME-REQ-006: The segment frame axis conventions in the table above shall be treated as the binding definition. Any deviation discovered during physical testing shall be treated as a mounting error and corrected before deployment, not compensated for in software.

---

## 6. Per-Node Mounting Transform Concept

### 6.1 Definition

The mounting transform `T_mount` for a given node is the fixed rotation from `F_node` to `F_segment`. It compensates for:
1. The fixed rotation of the ICM-20948 on the PCB relative to the enclosure (`T_sensor_to_node`)
2. The rotation of the node enclosure on the body relative to the desired segment frame (`T_node_to_segment`)

The full chain:
```
T_sensor_to_segment = T_node_to_segment ⊗ T_sensor_to_node
```

### 6.2 What Constitutes a Remounting Change

A remounting change is any physical change to the node's position or orientation on the body that exceeds the mounting tolerance. This includes:
- Removing and reattaching the strap
- Significant strap rotation or shift (> ~5°–10° estimated)
- Switching node from one body segment to another
- Switching the node to a different operator

A remounting change invalidates the session calibration (not the sensor calibration). The node must be re-session-calibrated before teleoperation resumes.

### 6.3 How Mounting Transform Is Applied

**In this architecture, the mounting transform is applied on the Jetson, not on the node.**

The node firmware transmits the raw fusion quaternion in `F_world` referenced to `F_sensor`. The Jetson applies `T_mount` to convert to `F_segment`. The Jetson stores `T_mount` as part of session state.

The `T_mount` for each node is established during the session calibration T-pose procedure and held in Jetson RAM for the duration of the session.

FRAME-REQ-007: The mounting transform `T_mount` shall not be baked into node firmware as a fixed rotation. It shall be computed by the Jetson during session calibration and applied in software. This preserves flexibility for varied mounting across operators and sessions.

---

## 7. Session Alignment Transform Concept

### 7.1 Definition

The session alignment transform `T_session` for a given node is the rotation computed during T-pose session calibration that aligns the fused orientation (in world frame, sensor frame) with the desired segment frame orientation at the canonical T-pose position.

`T_session` is the quaternion conjugate of the node's orientation at T-pose:
```
T_session = q_tpose*
```

During live teleoperation, the body-relative orientation of the segment is:
```
q_body_relative = T_session ⊗ q_current
```

### 7.2 Properties

- `T_session` is computed once per session during T-pose calibration
- `T_session` is stored in Jetson RAM only; it is NOT persisted to node NVS
- `T_session` becomes invalid if: (a) the node is remounted, (b) the session is ended, (c) recalibration is triggered
- A separate `T_session` exists for each of the 7 nodes

### 7.3 Why This Is Not the Mounting Transform

`T_session` captures the combined effect of:
1. The permanent `T_sensor_to_node` rotation (PCB-level)
2. The current-session mounting `T_node_to_segment` rotation (strap placement)
3. The world-frame gravity reference at T-pose time

`T_mount` is intended to describe only the strap mounting (item 2), which changes per session. In practice, for simplicity, the session calibration procedure computes a single `T_session` that absorbs all three. The distinction matters primarily for diagnostics — if the strap placement appears wildly inconsistent between sessions, it suggests items 1 or 3 may have changed unexpectedly.

---

## 8. T-Pose Alignment Overview

### 8.1 Default T-Pose Definition

T-pose is defined by the **human body posture**, not by sensor pointing directions. The operator's body geometry determines the correct pose; the sensors measure it.

| Body Part | Required Position |
|---|---|
| Spine | Erect and vertical |
| Head | Neutral (looking forward) |
| Both upper arms | Horizontal, extended laterally from shoulders (parallel to floor) |
| Both elbows | Fully extended (straight, 0° flexion) |
| Both forearms | Horizontal, continuous with upper arm |
| Both wrists | Neutral (no flexion, extension, radial, or ulnar deviation) |
| Palms | Facing downward |
| Feet | Shoulder-width apart, flat on floor |

The operator defines the pose. The sensors report what they measure. The T-pose session calibration extracts the transform between sensor output and the canonical body configuration — it does not require the sensors to be in any particular orientation a priori.

### 8.2 T-Pose Procedure (High-Level)

1. Operator dons all 7 nodes, strapped securely per mounting notes in Section 5.
2. Operator stands in T-pose as defined above.
3. Operator remains still for a configurable hold period (recommended: 3–5 seconds) while IMU fusion stabilizes.
4. The Jetson issues a "capture T-pose" command.
5. The Jetson reads the current quaternion from each node (averaged over the hold period).
6. The Jetson computes `T_session` for each node.
7. The Jetson validates each `T_session` against acceptance criteria (see Section 11).
8. If all 7 nodes pass, session calibration is declared valid and the system transitions to STREAMING state.

Full detail in `04_calibration_and_session_setup.md`.

### 8.3 What T-Pose Alignment Provides

T-pose alignment provides:
- `T_session` for each node: the transform that maps current-session sensor output to the canonical segment frame
- A known zero-reference for all joint angles (T-pose = all body joints at their reference configuration)
- A consistency check that mounting is reasonable (acceptance criteria gate)

T-pose alignment does NOT provide:
- Absolute orientation in a global earth-fixed frame (only local session reference)
- Compensation for gyro drift over time (drift is a separate ongoing concern)
- Magnetometer calibration (separate layer)

---

## 9. Why Mounting Alignment and Sensor Calibration Are Different Problems

This distinction is critical and must be understood by all engineers working on this system.

### 9.1 Sensor Calibration

**What it corrects:** Errors intrinsic to the ICM-20948 hardware.
- Gyro: DC bias (offset at zero rotation). Temperature-dependent. Exists without any mounting.
- Accelerometer: Zero-g offset (non-zero output at zero acceleration). Scale factor error.
- Magnetometer: Hard-iron (additive offset from local permanent magnets near the sensor). Soft-iron (scale and cross-coupling from ferromagnetic materials).

**When it changes:** Changes slowly over time and temperature. Does not change when the node is remounted.

**Where it is stored:** Node NVS. Persists across power cycles and sessions.

**Performed:** Periodically on a bench, not before every session.

### 9.2 Mounting Alignment

**What it corrects:** The angular error between how the node is physically placed on the body and the desired segment frame orientation.
- Example: If the chest node is rotated 15° clockwise when strapped to the sternum, mounting alignment captures this 15° correction.

**When it changes:** Every time the node is remounted (removed and reattached). Potentially changes between operators or even between sessions for the same operator.

**Where it is stored:** Jetson RAM only (as part of `T_session`). NOT persisted across power cycles or sessions.

**Performed:** During session calibration (T-pose) before every teleop session.

### 9.3 Why Merging These Would Be Wrong

| If merged... | Problem |
|---|---|
| Sensor cal includes mounting correction | Sensor cal becomes session-specific. Would need to be rerun every session (defeating persistence). Different operators would need different "sensor cals" for the same hardware. |
| Session cal includes sensor correction | T-pose procedure would need to estimate gyro bias, accel scale, and mag distortion in addition to mounting angle — conflating two measurement problems with very different requirements and noise characteristics. |
| Both stored in NVS | Session-specific data would persist across sessions, causing stale mounting corrections to be applied after remounting. |

FRAME-REQ-008: Sensor calibration data and session calibration results shall be stored in separate data structures with separate validity bits and separate invalidation triggers. This separation shall be enforced in both node firmware and Jetson-side session management.

---

## 10. Chest as Reference Frame Origin

### 10.1 Why Chest Is the Reference

Body-relative arm orientation is defined as the arm segment's orientation relative to the trunk. The chest node provides a continuously updated measure of trunk orientation in the world frame. The Jetson computes arm orientations relative to chest by:

```
q_chest_relative_arm = q_chest_session* ⊗ q_arm_session_relative
```

or equivalently, using dynamic chest orientation:

```
q_joint_equivalent = q_chest* ⊗ q_arm
```

This is the fundamental decomposition required before any joint angle can be meaningfully extracted or mapped to robot joints.

### 10.2 Chest Node Failure Consequence

If NODE_CHEST data is unavailable:
- The body reference frame `F_chest` cannot be updated
- All arm joint interpretations become undefined (or can be computed only relative to a stale/last-known chest orientation)
- Safe teleoperation cannot be guaranteed

The system shall define an explicit "chest unavailable" degraded mode. See `09_node_and_network_state_machines.md` and `06_runtime_health_monitoring_and_faults.md`.

FRAME-REQ-009: The chest node orientation shall be treated as a live, continuously updated input to arm interpretation — not a one-time calibration constant. A stale chest orientation is a fault condition for downstream arm interpretation, not a minor inconvenience.

---

## 11. Acceptance Tests

### 11.1 Axis Sanity Test

**Procedure for each node individually:**

| Test | Expected Result |
|---|---|
| Tilt node such that `+Y_segment` points upward (toward gravity) | Quaternion encodes ~90° rotation about X from upright; accel `+Y` component ≈ +g |
| Rotate node 90° clockwise about `+Y_segment` axis | Quaternion encodes ~90° rotation; should match expected body segment motion direction |
| Rotate node forward (about `+X_segment` axis) | Quaternion encodes expected anterior tilt |

**Pass criterion:** All rotations match expected quaternion values within ±5°.

### 11.2 Mounting Consistency Test

**Procedure:**
1. Mount node on body segment, run session calibration (T-pose).
2. Record `T_session`.
3. Remove and remount in the same position.
4. Run session calibration again.
5. Compare `T_session` from both attempts.

**Pass criterion:** Angular deviation between the two `T_session` values ≤ 5° for all 7 nodes.

### 11.3 Chest-Relative Sanity Test

**Procedure:**
1. Complete session calibration with all 7 nodes.
2. Rotate torso 30° to the right while holding arms completely still relative to torso.
3. Observe chest node quaternion change (~30° yaw).
4. Observe arm node quaternion changes.
5. Compute chest-relative arm orientations.

**Pass criterion:** Chest-relative arm quaternions remain within ±3° of their T-pose values throughout the torso rotation (arms did not move relative to torso, so relative quaternions should be stable).

**Failure mode revealed:** If chest-relative arm orientations change significantly during pure torso rotation, either the chest quaternion is not propagating correctly or the chest-relative decomposition has a sign error.

### 11.4 Quaternion Convention Test

| Test Scenario | Expected Quaternion (approximate) |
|---|---|
| Node flat, upright, no rotation (identity pose) | `[1, 0, 0, 0]` |
| Node rotated 90° CCW about world Z (yaw) | `[0.707, 0, 0, 0.707]` |
| Node tilted 90° forward (pitch) about X | `[0.707, 0.707, 0, 0]` |

All within ±5° tolerance.

---

## 12. Open Questions

| ID | Question | Risk |
|---|---|---|
| FRAME-OQ-001 | Is the ISB anatomical axis convention appropriate for all 7 segments, or should a different convention be adopted for the wrist/hand? | Medium — wrist pronation/supination axis may not align cleanly with a standard ISB wrist frame |
| FRAME-OQ-002 | Should the Jetson apply the mounting transform, or should the node firmware apply it locally after receiving `T_session` from the Jetson? | Low-medium — recommendation is Jetson-side, but if latency requires earlier application this changes firmware design |
| FRAME-OQ-003 | What is the maximum acceptable angular error from T-pose mounting variation before session calibration is rejected? | Medium — 5° is suggested but not yet validated against robot performance requirements |
| FRAME-OQ-004 | Does the downstream kinematic model require world-frame absolute orientation or only chest-relative orientation? | High — affects whether magnetometer quality matters for robot arm control (it does not for purely relative orientation, but does for absolute orientation) |
| FRAME-OQ-005 | Should frame definitions use anatomical (ISB) convention or robotics-standard convention (e.g., DH-style)? | Medium — must be resolved before phase-2 kinematic mapping begins |
