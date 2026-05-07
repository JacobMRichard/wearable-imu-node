# 11 — Phase 2 Handoff and Open Questions
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

Phase 2 begins where this contract ends.

---

## Table of Contents

1. [What the Jetson May Assume from the Sensing Layer](#1-what-the-jetson-may-assume-from-the-sensing-layer)
2. [Resolved Questions (No Longer Open)](#2-resolved-questions-no-longer-open)
3. [Remaining Open Questions](#3-remaining-open-questions)
4. [Phase 2 Handoff Notes by Area](#4-phase-2-handoff-notes-by-area)
5. [Highest-Risk Issues Before Phase 2](#5-highest-risk-issues-before-phase-2)
6. [Recommended Phase 2 Document Order](#6-recommended-phase-2-document-order)

---

## 1. What the Jetson May Assume from the Sensing Layer

The following are guaranteed by the sensing-layer specification, contingent on all acceptance tests in `10_validation_and_acceptance_test_plan.md` passing.

### 1.1 Data Format

| Guarantee | Detail |
|---|---|
| **Production packet** | Fixed 48 bytes, protocol_version 0x01, little-endian, CRC-16/MODBUS. Format frozen at TEST-NODE-003 pass. |
| **Quaternion** | 4× float32 `[w,x,y,z]`, Hamilton convention, passive/alias, Z-up world frame, unit normalized. `QUATERNION_VALID=1` only when the quaternion passed all firmware sanity checks. |
| **Angular velocity** | 3× float32 `[x,y,z]` in rad/s, bias-corrected, right-hand rule. Present in every production packet. |
| **Timestamp** | 64-bit microsecond, node-local monotonic from boot. Not Jetson-synchronized. Used for within-node continuity; cross-trunk alignment uses Jetson arrival timestamps. |
| **Sequence number** | 32-bit, increments every fusion cycle. Nominal gap ≈ f_fusion/f_poll ≈ 2. Reset on power cycle only. |
| **Status bitfield** | 16-bit, always present. Key bits: `QUATERNION_VALID` (bit 0), `SESSION_CAL_VALID` (bit 3), `SENSOR_CAL_VALID` (bit 4), `FAULT_CLASS[1:0]` (bits 11–12). |

### 1.2 Calibration

| Guarantee | Detail |
|---|---|
| **Sensor calibration applied** | Gyro bias, accel offset/scale, mag hard/soft iron corrections are applied before fusion. `SENSOR_CAL_VALID=1` confirms NVS CRC passed at boot. |
| **No T_session in packet** | The transmitted quaternion is raw world-frame (F_world → F_sensor). The Jetson applies T_session to obtain body-relative orientation. |
| **Session calibration gated** | `SESSION_CAL_VALID=1` only after a passing T-pose. Packets before T-pose are marked with this bit cleared. |
| **T_session is Jetson RAM only** | Session calibration transforms are computed by the Jetson during T-pose and stored in Jetson RAM. They are not stored in node NVS and are not retransmitted per-packet. |

### 1.3 Network

| Guarantee | Detail |
|---|---|
| **Polled architecture** | Nodes respond only to Jetson polls. No spontaneous transmission. |
| **Two independent trunks** | Trunk A (3 left arm nodes), Trunk B (4 right+chest nodes). Independent physical buses, independent bus managers. |
| **ChestRecord shared** | NODE_CHEST quaternion maintained in a shared Jetson data structure (`ChestRecord`) accessible to both arm pipelines. `ChestRecord.valid` is the gate for all chest-relative computation. |
| **Freshness thresholds fixed** | Node stale: 50 ms. Chest stale: 100 ms. Trunk timeout: 500 ms. Cross-trunk skew invalid: > 15 ms. |
| **System health state** | Computed every polling cycle. `SYSTEM_NOMINAL` and `SYSTEM_WARNING` permit teleop. All other states prohibit it. |

### 1.4 Safety Guarantees

| Guarantee | Detail |
|---|---|
| **No sensing-layer rate limiting** | The sensing layer does not suppress, clamp, or rate-limit orientation output. Phase 2 receives unfiltered human motion intent. |
| **No robot commands from nodes** | Node firmware contains no kinematics, joint limits, or CAN code. |
| **Fault declaration is immediate** | CHEST_UNAVAILABLE, TRUNK_B_DOWN, and SYSTEM_FAULT are declared within one polling cycle (≤ 10 ms) of the triggering condition. |
| **Sensing layer does not execute safe-home** | Safe-home trajectory generation is the Jetson CAN layer's responsibility. The sensing layer declares the fault; the CAN layer acts on it. |

---

## 2. Resolved Questions (No Longer Open)

These questions were open in the v1.0 draft and are now closed.

| Question | Resolution | Where Specified |
|---|---|---|
| End-to-end latency target | ≤ 50 ms typical, ≤ 80 ms worst-case | SYS-REQ-016; `07` Section 7.4 |
| Cross-trunk sync strategy | Nearest-valid-frame; skew ≤ 8 ms target, > 15 ms invalid | NET-REQ-018–020; `08` PKT-REQ-032–033 |
| Chest freshness threshold | 100 ms, fixed | NET-REQ-021; `08` PKT-REQ-030 |
| Node stale threshold | 50 ms, fixed | `08` PKT-REQ-023 |
| Trunk timeout | 500 ms, fixed | NET-REQ-025 |
| Polling rate | 100 Hz per node, phase-1 baseline | PROC-REQ-002; `07` Section 7 |
| IMU ↔ ESP interface | SPI, always | SYS-REQ-018; `01` NODE-REC-001 promoted to REQUIRED |
| Actuator interface | CAN (Jetson → RobStride / CubeMars) | SYS-REQ-014 |
| Chest failure behavior | Immediate halt + safe-home over CAN | HEALTH-REQ-009; `06` Section 11 |
| Packet format | Fixed 48 bytes, protocol_version 0x01 | `08` v2.0 |
| Global vs. trunk-local IDs | Global unique IDs 0x00–0x06 | NET-REQ-012 |
| Internal trunk data structures | Index by global node_id; trunk is a node attribute | `07` Section 6 |

---

## 3. Remaining Open Questions

These are the genuinely unresolved questions that phase 2 must address before implementation begins.

| ID | Question | Impact | Owner |
|---|---|---|---|
| OQ-001 | Is absolute orientation accuracy (±N°) required, or only relative motion accuracy? | If absolute: magnetometer calibration requirements are stricter and environment must be characterized. If relative only: 6-axis mode is fully acceptable and mag quality is advisory. | System architect |
| OQ-002 | What is the required safe-home trajectory profile? | The sensing layer declares the fault; the CAN layer needs a pre-defined safe trajectory. Without this, "safe-home" is undefined. | Phase-2 kinematics + CAN team |
| OQ-003 | What are the RobStride and CubeMars CAN message formats, update rates, and position/velocity command semantics? | Required to implement the actuator interfaces in phase 4. | CAN/actuator team |
| OQ-004 | What is the human-to-robot DOF mapping and teleop gain per joint? | Required to implement teleop mapping in phase 2. Gains affect responsiveness and safety margin. | Robotics/teleop team |
| OQ-005 | What is the robot's kinematic model (DH parameters or equivalent)? | Required for FK/IK in phase 2. | Mechanical/robotics team |
| OQ-006 | Long-session yaw drift policy: at what accumulated drift does the operator get a recalibration prompt? | In 6-axis mode, yaw drifts ≈ 0.05 dps × session time. At 20 minutes in 6-axis mode: ≈ 60° drift. This must be bounded by policy. | System architect |

---

## 4. Phase 2 Handoff Notes by Area

### 4.1 Body Frame Construction (First Priority)

The body frame construction is the first piece of Jetson-side code to write. Everything else depends on it.

**Input:** 7 quaternion packets (timestamped, world-frame) + 7 T_session transforms (computed at T-pose, held in Jetson RAM).

**Step 1 — Apply T_session to each node:**
```
q_session_relative[node] = T_session[node]* ⊗ q_current[node]
```
This converts each node's world-frame quaternion into a session-relative orientation (T-pose = identity).

**Step 2 — Compute chest-relative arm orientations:**
```
q_chest_rel[arm_node] = q_session_relative[CHEST]* ⊗ q_session_relative[arm_node]
```
This is the core decomposition. It removes trunk rotation from each arm segment's orientation.

**Step 3 — Cross-trunk skew check (mandatory before using result):**
```
skew_ms = |t_last_trunk_a_arrival_ms - t_last_trunk_b_arrival_ms|
if skew_ms > 15: body frame invalid for this cycle
```

**Preconditions (all must be true before Step 1):**
- `ChestRecord.valid == true`
- All used arm nodes have `QUATERNION_VALID=1` and `SESSION_CAL_VALID=1`
- `skew_ms ≤ 15 ms`
- System state is SYSTEM_NOMINAL or SYSTEM_WARNING

**Reference documents:** `02_coordinate_frames_mounting_and_body_map.md` (Sections 6–8), `04_calibration_and_session_setup.md` (Section 7), `08_packet_protocol_and_data_contract.md` (Section 12).

### 4.2 Arm Kinematic Model

**Input:** Chest-relative quaternion per arm segment from Section 4.1.

**What phase 2 must define:**
- Which segment quaternion pairs correspond to which joints (e.g., shoulder = chest vs. upper arm; elbow = upper arm vs. forearm)
- Joint angle extraction formula from segment quaternion pair
- Zero reference: T-pose defines all joints at their reference configuration (zero angles)
- Anatomical constraints: shoulder 3-DOF, elbow 1-DOF, wrist 3-DOF

**Reference documents:** `02_coordinate_frames_mounting_and_body_map.md` Section 5 (body map table defines segment frame axes).

### 4.3 Teleop Mapping and Scaling

**Input:** Joint angles from kinematic model.

**What phase 2 must define:**
- Human joint range → robot joint range scaling per joint (teleop gain)
- Singularity avoidance near joint limits
- Handling of joints where human and robot DOF do not correspond 1:1

### 4.4 Motion Limiting and Safety

**Input:** Robot joint commands from teleop mapping.

**What phase 2 must implement:**
- Robot joint position hard stops (per actuator spec)
- Robot joint velocity limits (rate limiting on Jetson, not on sensing nodes)
- Emergency stop: on any sensing fault (CHEST_UNAVAILABLE, SYSTEM_FAULT, etc.), immediately stop issuing new commands and execute safe-home over CAN
- Safe-home trajectory: pre-defined joint trajectory that moves the robot to a known safe configuration at a controlled velocity

**Critical integration point with sensing layer:**
```
if (system_state != NOMINAL and system_state != WARNING):
    halt_new_commands()
    execute_safe_home_over_CAN()
```
This check runs every Jetson processing cycle. It is the single most important integration point between the sensing layer and the robot safety layer.

### 4.5 CAN Actuator Interfaces

**RobStride and CubeMars over CAN — both are phase-4 specs.** Phase 2 must define the interface contract before implementing it:
- CAN message format (standard or extended frame, message IDs)
- Update rate requirement per actuator type (likely 500–1000 Hz for position/velocity loop)
- Command types: position, velocity, torque
- Feedback: position, velocity, current
- Error/fault signaling

**Sensing layer update rate vs. actuator update rate:** The sensing layer delivers at 100 Hz. If actuators require 1000 Hz, the Jetson controller must interpolate between 100 Hz sensing updates using the gyro angular velocity to propagate orientation between samples. The gyro data in the production packet is present specifically to support this.

### 4.6 Long-Session Drift Management

In 6-axis mode (magnetometer excluded), yaw drift accumulates at the gyro bias residual rate (≈ 0.05 dps after calibration = 3°/min). For a 20-minute session entirely in 6-axis mode, accumulated yaw drift reaches ~60°.

Phase 2 must implement:
- A drift monitor that estimates accumulated yaw drift from 6-axis operation time
- An operator alert when estimated yaw drift exceeds a threshold (suggested: ±15°)
- A lightweight mid-session recalibration path that does not require a full T-pose (e.g., a "return arms to sides" zero-reference update)

---

## 5. Highest-Risk Issues Before Phase 2

Ranked by consequence if unresolved when phase-2 implementation begins.

| Rank | Issue | Consequence if Unresolved |
|---|---|---|
| 1 | **Quaternion convention physically unverified (TEST-NODE-003 not yet run)** | All kinematic code written on an unverified convention. A single axis inversion or sign error corrupts every downstream computation silently. This test must pass before any phase-2 code is written. |
| 2 | **T-pose remount variance not characterized (TEST-CAL-003 not yet run)** | If session-to-session mounting variation exceeds 5°, the body-frame zero reference shifts unpredictably between sessions. All joint-space limits defined against T-pose become unreliable. Must be measured on actual hardware before accepting. |
| 3 | **Safe-home trajectory not defined** | When the sensing layer declares CHEST_UNAVAILABLE, the CAN layer has no trajectory to execute. The robot will either freeze in place (acceptable but not ideal) or require manual intervention. Define before any robot motion testing. |
| 4 | **Cross-trunk skew behavior unvalidated on real hardware** | The 8 ms target and 15 ms invalid threshold are analytically derived. Actual Jetson scheduling jitter, FreeRTOS task latency on nodes, and USB-serial latency for RS-485 adapters may produce larger skew than calculated. Must be measured in TEST-DUAL-001 before accepting. |
| 5 | **Magnetometer quality in actual robot environment unknown** | The robot chassis (steel actuators, CAN cables, motors) is a significant magnetic disturbance source. If all nodes are forced into 6-axis mode near the robot, yaw drift becomes the dominant error source. Characterize the magnetic environment before accepting 6-axis as the typical operating mode. |
| 6 | **Actuator CAN message format undefined** | Safe-home cannot be implemented without knowing how to command zero velocity over CAN. Must be defined before any robot motion work begins. |

---

## 6. Recommended Phase 2 Document Order

Write these documents in this order. Each depends on the one before it.

| Order | Document | Depends On |
|---|---|---|
| 1 | `20_body_frame_construction.md` | This doc; TEST-NODE-003 pass; TEST-CAL-003 pass |
| 2 | `21_arm_kinematic_model.md` | `20`; `02` coordinate frames |
| 3 | `22_safe_home_trajectory.md` | CAN interface contract; actuator specs |
| 4 | `23_motion_limiting_and_safety.md` | `21`; `22`; sensing layer fault declarations |
| 5 | `24_teleop_mapping_and_scaling.md` | `21`; `23` |
| 6 | `25_robstride_can_interface.md` | Actuator datasheet; `22`; `23` |
| 7 | `26_cubemars_can_interface.md` | Actuator datasheet; `22`; `23` |
| 8 | `27_end_to_end_latency_budget.md` | All prior docs; measured timing from test suite |
| 9 | `28_system_integration_test_plan.md` | All prior docs |

**`22_safe_home_trajectory.md` is written third** (not last) because it is a safety prerequisite for any robot motion testing. No joint movement shall occur without a defined safe-home response.
