# 00 — System Context
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [System Overview](#2-system-overview)
3. [Top-Level Data Flow Diagram](#3-top-level-data-flow-diagram)
4. [Component Roles](#4-component-roles)
5. [Dual-Trunk Topology Rationale](#5-dual-trunk-topology-rationale)
6. [Why the Chest Node Is Not Just Another Sensor](#6-why-the-chest-node-is-not-just-another-sensor)
7. [Why Both Arms Depend on Chest Data](#7-why-both-arms-depend-on-chest-data)
8. [Architectural Consequences of Split Left and Right/Chest Trunks](#8-architectural-consequences-of-split-left-and-rightchest-trunks)
9. [Why Local Node Computation Is Beneficial](#9-why-local-node-computation-is-beneficial)
10. [Why Robot Motion Limiting Does Not Belong on the ESP Nodes](#10-why-robot-motion-limiting-does-not-belong-on-the-esp-nodes)
11. [Why Wearable Remounting Forces Session Calibration](#11-why-wearable-remounting-forces-session-calibration)
12. [Future Robot Context](#12-future-robot-context)
13. [System-Level Requirements](#13-system-level-requirements)
14. [Assumptions and Open Questions](#14-assumptions-and-open-questions)

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

This contract is the binding output definition for the entire sensing layer. It applies equally to all 7 nodes and is referenced consistently across all documents in this package.

---

## 1. Purpose and Scope

This document defines the top-level system context for the wearable IMU teleoperation sensing subsystem. It establishes the architectural intent, component roles, topology rationale, and design constraints that govern all lower-level specifications in this package.

**In scope:** Everything from physical human body motion through the RS-485 network to the point where the Jetson host receives and validates a sensing-layer data packet.

**Out of scope (phase 2 and beyond):** Body-segment interpretation, teleop mapping, robot kinematics, motion limiting, safety enforcement, actuator protocol generation (RobStride, CubeMars).

The decisions documented here are **architectural positions** — they constrain all subsequent design documents. Changes to any position stated here require review of all downstream specs.

---

## 2. System Overview

The sensing subsystem translates human upper-body and arm motion into a structured, timestamped, health-annotated stream of body-segment orientation estimates. These estimates are the input contract for all later Jetson-side processing.

### 2.1 Physical Configuration

| Layer | Component | Count | Notes |
|---|---|---|---|
| Sensing | ICM-20948 IMU | 7 | One per wearable node |
| Compute | XIAO ESP32-C3 | 7 | One per wearable node |
| Bus interface | THVD1450D RS-485 transceiver | 7 | One per wearable node |
| Network trunk | RS-485 bus | 2 | Left arm trunk; Right+Chest trunk |
| Master | Jetson Orin Nano Super | 1 | Host/master for both trunks |

### 2.2 Node Placement and Trunk Assignment

| Logical Node ID | Body Segment | Trunk |
|---|---|---|
| NODE_CHEST | Chest / torso reference | Right/Chest Trunk (Trunk B) |
| NODE_L_UPPER | Left upper arm | Left Arm Trunk (Trunk A) |
| NODE_L_FORE | Left forearm | Left Arm Trunk (Trunk A) |
| NODE_L_WRIST | Left wrist/hand | Left Arm Trunk (Trunk A) |
| NODE_R_UPPER | Right upper arm | Right/Chest Trunk (Trunk B) |
| NODE_R_FORE | Right forearm | Right/Chest Trunk (Trunk B) |
| NODE_R_WRIST | Right wrist/hand | Right/Chest Trunk (Trunk B) |

**Trunk A (Left Arm):** NODE_L_UPPER, NODE_L_FORE, NODE_L_WRIST — 3 nodes  
**Trunk B (Right/Chest):** NODE_CHEST, NODE_R_UPPER, NODE_R_FORE, NODE_R_WRIST — 4 nodes

---

## 3. Top-Level Data Flow Diagram

```
══════════════════════════════════════════════════════════════════════
                    HUMAN OPERATOR
══════════════════════════════════════════════════════════════════════
        │ Physical upper-body and arm motion
        ▼
┌───────────────────────────────────────────────────────────────────┐
│  7 × WEARABLE SENSING NODES (strapped to body)                    │
│                                                                   │
│  Each node:                                                       │
│    ICM-20948                                                      │
│      └─ raw accel, gyro, mag (I²C or SPI)                        │
│    XIAO ESP32-C3                                                  │
│      ├─ reads raw sensor data                                     │
│      ├─ applies sensor calibration                                │
│      ├─ runs on-board Madgwick fusion                             │
│      ├─ produces quaternion orientation estimate                  │
│      ├─ appends timestamps, sequence numbers, health flags        │
│      └─ serializes RS-485 response packet                         │
│    THVD1450D                                                      │
│      └─ drives RS-485 half-duplex bus                             │
└───────────────────────────────────────────────────────────────────┘
        │                             │
        │ Trunk A: Left Arm           │ Trunk B: Right/Chest
        │ (3 nodes: L_UPPER,          │ (4 nodes: CHEST,
        │  L_FORE, L_WRIST)           │  R_UPPER, R_FORE, R_WRIST)
        │                             │
        ▼                             ▼
══════════════════════════════════════════════════════════════════════
                JETSON ORIN NANO SUPER (bus master, both trunks)
══════════════════════════════════════════════════════════════════════
        │
        │  • Bus arbitration and polling schedule
        │  • Packet validation and freshness checks
        │  • Time alignment across both trunks
        │  • Unified 7-node orientation dataset
        │  • Chest reference dissemination to left arm consumer
        │
        ▼
══════════════════════════════════════════════════════════════════════
             PHASE 2: BODY INTERPRETATION (Jetson software)
══════════════════════════════════════════════════════════════════════
        │
        │  • Segment-relative orientation extraction
        │  • Chest-relative arm frame normalization
        │  • Trunk/arm decomposition into body-space joints
        │
        ▼
══════════════════════════════════════════════════════════════════════
             PHASE 3: TELEOP MAPPING AND ROBOT KINEMATICS
══════════════════════════════════════════════════════════════════════
        │
        │  • Human-to-robot DOF mapping
        │  • Workspace limiting (robot joint limits)
        │  • Speed and acceleration limiting
        │  • Safety enforcement
        │
        ▼
══════════════════════════════════════════════════════════════════════
             PHASE 4: ACTUATOR COMMAND GENERATION  (Jetson → CAN bus)
══════════════════════════════════════════════════════════════════════
        │
        │  Jetson generates joint commands and transmits over CAN
        │
        ├──► RobStride actuators (CAN protocol)
        └──► CubeMars actuators  (CAN protocol)
```

---

## 4. Component Roles

### 4.1 ICM-20948 IMU

**Role:** Inertial and magnetic sensing on each node.

The ICM-20948 is a 9-axis IMU providing:
- 3-axis accelerometer: range configurable, ±2 g to ±16 g
- 3-axis gyroscope: range configurable, ±250 dps to ±2000 dps
- 3-axis magnetometer (AK09916 embedded): ±4900 µT full-scale, 16-bit

**Responsibilities:**
- Produce raw sensor readings for the local XIAO ESP32-C3
- Provide deterministic data on each read cycle
- No computation beyond raw ADC conversion and self-test registers

**Assumptions:**
- Interface to XIAO: I²C or SPI (see `01_node_hardware_architecture.md`)
- Internal sample rate configurable; must be set ≥ the node fusion rate
- Magnetometer update rate is lower than accel/gyro; this is a known constraint

**Does NOT do:**
- Orientation fusion
- Robot control
- RS-485 communication

### 4.2 XIAO ESP32-C3

**Role:** Per-node embedded compute: sensor reading, fusion, packetization, RS-485 communication.

**Responsibilities:**
- Poll the local ICM-20948 at the configured acquisition rate
- Apply sensor calibration corrections (bias, scale)
- Execute the on-board Madgwick AHRS filter to produce quaternion orientation
- Maintain sequence numbers and microsecond-resolution timestamps
- Evaluate local health and quality metrics
- Construct and transmit RS-485 response packets when polled by the Jetson master
- Persist sensor calibration data to nonvolatile storage (NVS/flash)

**Does NOT do:**
- Inverse kinematics
- Robot joint command generation
- Motion limiting
- Cross-node data aggregation
- Chest-relative arm normalization (deferred to Jetson)

**Resource constraints:**
- Single-core RISC-V at 160 MHz
- 400 KB SRAM; 4 MB flash
- No floating-point hardware (software FP only); Madgwick must be tuned to fit budget
- No operating system; bare-metal or FreeRTOS with deterministic task scheduling required

### 4.3 THVD1450D RS-485 Transceiver

**Role:** Physical-layer RS-485 half-duplex bus interface.

**Responsibilities:**
- Drive the RS-485 differential pair from XIAO UART TX
- Receive RS-485 differential signals to XIAO UART RX
- Provide direction control via DE/RE pin driven from XIAO GPIO
- Provide ESD protection and common-mode rejection per THVD1450D datasheet

**Key characteristics:**
- Supports data rates up to 40 Mbps (operating rate for this system: ≤ 1 Mbps; see `07_dual_rs485_network_architecture_and_bus_contract.md`)
- 3.3 V logic compatible (matches XIAO ESP32-C3 I/O)
- Bus-fault protection: ±35 V absolute maximum bus voltage

**Does NOT do:**
- Packet framing
- Addressing
- Timing arbitration

### 4.4 Left Arm Trunk (Trunk A)

**Role:** RS-485 half-duplex network segment carrying left arm node data.

Carries polling traffic from the Jetson and response packets from NODE_L_UPPER, NODE_L_FORE, NODE_L_WRIST.

**Architectural note:** Trunk A carries no chest data. Chest data arrives separately over Trunk B. Left arm kinematic interpretation therefore requires cross-trunk data unification on the Jetson. Trunk A is completely isolated at the physical bus level from Trunk B.

### 4.5 Right/Chest Trunk (Trunk B)

**Role:** RS-485 half-duplex network segment carrying right arm node data and the global body reference (chest).

Carries polling traffic from the Jetson and response packets from NODE_CHEST, NODE_R_UPPER, NODE_R_FORE, NODE_R_WRIST.

**Architectural note:** The chest node lives on this trunk. Its data serves as the primary body reference for both right arm interpretation (same trunk) and left arm interpretation (cross-trunk). Trunk B failure is categorically more severe than Trunk A failure because it also takes down the shared body reference.

### 4.6 Jetson Orin Nano Super

**Role:** Bus master for both trunks; primary compute host for all post-sensing processing.

**Phase 1 (sensing layer) responsibilities:**
- Drive polling on Trunk A (left arm)
- Drive polling on Trunk B (right/chest)
- Receive, validate, and time-stamp arriving node packets
- Enforce packet freshness and sequence continuity
- Maintain per-node health state
- Maintain per-trunk health state
- Provide unified 7-node orientation dataset to phase-2 consumers
- Detect chest-node dropout and propagate appropriate system degradation

**Phase 2+ responsibilities (out of scope here):**
- Chest-relative arm segment interpretation
- Teleop DOF mapping
- Motion and safety limiting
- FK/IK
- Actuator command generation (RobStride, CubeMars)

---

## 5. Dual-Trunk Topology Rationale

### 5.1 Why Two Trunks Instead of One

A single 7-node RS-485 trunk would be physically and logically feasible but is architecturally inferior for this application for the following reasons:

**Cable routing and wearability.** The left arm and right arm are physically separated by the human torso. A single RS-485 trunk connecting all 7 nodes would require cable to cross the torso and back, increasing cable length, routing complexity, and wearability friction. Splitting into a left-arm trunk and a right/chest trunk reduces cable runs to each side of the body.

**Fault isolation.** On a single trunk, a node with a stuck-high driver will corrupt communication for all remaining 7 nodes. With two trunks, a physical fault on the left arm trunk does not affect the right/chest trunk. The right arm and chest node remain operational. This improves graceful degradation in the field.

**Timing budget.** 7 nodes polled sequentially on one trunk at 1 Mbps with typical packet sizes (see `08_packet_protocol_and_data_contract.md`) requires more per-cycle budget than two independent 3-node and 4-node trunks polled in parallel on two Jetson serial contexts. Parallel trunk polling reduces worst-case latency for a full-body data frame.

**Bus loading.** Fewer nodes per trunk means lower stub count, lower capacitive loading, and more margin for termination design.

### 5.2 What the Split Creates

The dual-trunk split is not free. It introduces:

1. **Cross-trunk data fusion requirement.** The Jetson must maintain two independent bus-management contexts and align data temporally across both trunks before delivering a unified orientation frame.

2. **Chest dependency asymmetry.** The chest node lives on Trunk B. Left arm interpretation (Trunk A) requires chest data from Trunk B. The Jetson must explicitly propagate chest orientation to the left-arm consumer pipeline.

3. **Independent startup/timeout states.** Each trunk can be in a different operational state. The system must define behavior for all combinations (see `09_node_and_network_state_machines.md`).

4. **Two serial interfaces on the Jetson.** The Jetson must dedicate two independent UART/RS-485 contexts. These must be managed as independent half-duplex networks.

---

## 6. Why the Chest Node Is Not Just Another Sensor

The chest node (NODE_CHEST) is architecturally distinct from all arm nodes:

**It is the global body reference.** Human arm orientation is only interpretable relative to the trunk. If the human rotates their torso, arm-absolute orientations change even if no arm joints move. The chest node's orientation estimate anchors all arm segment estimates into a coherent body-referenced frame.

**It is required by both arms.** The left arm (Trunk A) and right arm (Trunk B) both must reference the chest frame. This means chest data must reach both the left-arm and right-arm interpretation pipelines, regardless of trunk membership.

**Its failure mode is categorically different.** If NODE_L_WRIST goes offline, only left wrist data is lost. If NODE_CHEST goes offline, the body reference for both arms is lost. The Jetson must treat chest-node failure as a distinct and more severe degradation class.

**It contributes no joint directly but is necessary for all joints.** No robot joint directly corresponds to chest orientation (in this architecture). Yet no robot joint can be correctly computed without it.

**Design consequence:** NODE_CHEST packets must be consumed immediately upon arrival and cached by the Jetson for distribution to both trunk-side interpretation pipelines. Chest data freshness must be monitored independently of arm-node freshness.

---

## 7. Why Both Arms Depend on Chest Data

### 7.1 The Physical Argument

Consider the human holding their left arm at a fixed joint angle while rotating their torso 45° to the right. From an absolute inertial reference, the left upper arm IMU reports a 45° change in orientation. No left arm joint moved. The correct interpretation requires knowing that the trunk rotated 45° and subtracting that — leaving a zero joint-space change.

Without chest reference: the teleop system would incorrectly command the robot's left arm to move.  
With chest reference: the chest orientation is subtracted from the arm node orientation, yielding the correct body-relative arm orientation.

This decomposition is performed on the Jetson, not on the arm nodes. But it requires valid, fresh chest orientation data at the time the arm data is processed.

### 7.2 The Formal Decomposition

Let:
- `q_chest` = quaternion orientation of chest node (world frame → chest segment frame)
- `q_l_upper` = quaternion orientation of left upper arm node (world frame → left upper arm segment frame)

The chest-relative left upper arm orientation is:
```
q_chest_to_l_upper = q_chest* ⊗ q_l_upper
```
where `q_chest*` is the quaternion conjugate (inverse for unit quaternions) and `⊗` is quaternion multiplication.

This subtraction requires `q_chest` to be valid and fresh. Stale or invalid chest data means this decomposition cannot be trusted, regardless of arm node quality.

### 7.3 Consequence for Data Synchronization

The Jetson must ensure that when computing body-relative arm orientations, it uses temporally consistent data: arm node quaternions and chest quaternion from approximately the same time window. The acceptable staleness tolerance for chest data relative to arm data is an open parameter (see `11_phase2_handoff_and_open_questions.md`).

---

## 8. Architectural Consequences of Split Left and Right/Chest Trunks

The following are non-obvious engineering consequences of the dual-trunk split that must be accounted for in all downstream specifications:

### 8.1 No Natural Synchronization Point

Trunk A and Trunk B are physically separate buses. Packets arriving on each trunk are not inherently time-aligned. The Jetson must implement a temporal alignment mechanism (e.g., timestamp-based interpolation or nearest-valid-frame matching) to produce a unified body state. The sensing layer must provide high-quality timestamps on every packet to enable this.

### 8.2 Differential Latency

The two trunks are polled from separate Jetson serial contexts, potentially at slightly different phase offsets. Even at the same polling rate, a packet from NODE_CHEST and a packet from NODE_L_UPPER may arrive at the Jetson tens of milliseconds apart within the same nominal "frame." The sensing contract must include per-packet timestamps so the Jetson can reason about temporal alignment rather than assuming simultaneous arrival.

### 8.3 Independent Failure Modes

The following failure states are distinct and must be handled differently:
- Trunk A fully down (left arm unavailable, chest and right arm intact)
- Trunk B fully down (right arm AND chest unavailable)
- NODE_CHEST down with rest of Trunk B intact
- Single node on either trunk down

Trunk B failure is not equivalent to Trunk A failure because of the chest dependency. Specifications for degraded operation must address each case separately.

### 8.4 Chest Data Propagation Latency

Chest data arrives over Trunk B. Before it can be used for left arm interpretation, it must traverse: Trunk B RS-485 → Jetson serial buffer → packet validation → Jetson shared memory or IPC → left-arm interpretation pipeline. This propagation latency must be bounded and documented, as it affects the effective temporal accuracy of left-arm body-relative orientation estimates.

### 8.5 Trunk Discovery Is Not Coupled

At startup, Trunk A may complete its node-discovery sequence before Trunk B does, or vice versa. The sensing layer must not enforce a dependency between trunks for individual trunk bring-up. The Jetson must support each trunk becoming operational independently. However, the system must not declare "session ready for teleoperation" until both trunks are fully operational and session calibration is complete for all nodes.

---

## 9. Why Local Node Computation Is Beneficial

SYS-RAT-001: Each XIAO ESP32-C3 runs the Madgwick orientation filter locally rather than transmitting raw sensor data and filtering centrally on the Jetson.

**Rationale:**

| Factor | Raw IMU Transmission | Local Fusion |
|---|---|---|
| RS-485 bandwidth per node | ~100–200 bytes/packet (6 floats raw) vs. ~50–80 bytes (1 quaternion) | Reduced bandwidth |
| Jetson CPU load | 7× real-time fusion threads required | Negligible for fusion |
| Filter latency | Network latency + Jetson-side filter delay | Filter runs at local rate, only result transmitted |
| Clock coupling | Fusion dt depends on cross-device clock alignment | Each node's dt is locally consistent |
| Fault independence | If Jetson fusion thread crashes, all orientation data lost | Node filter independent; one node fault does not affect others |
| Startup sequencing | Jetson must coordinate 7 parallel filter initializations | Each node initializes its own filter independently |

**Conclusion:** Local fusion on each node reduces RS-485 bandwidth requirements, decouples filter initialization per node, improves fault independence, and offloads computational burden from the Jetson for a task that is well within the XIAO ESP32-C3's capability.

SYS-RAT-002: Raw IMU data transmission is an incorrect primary contract because it transfers the burden of sensor calibration correction, dt management, and filter state management to the Jetson for each of 7 independent nodes simultaneously. This does not scale well and introduces coupling that impairs graceful degradation.

---

## 10. Why Robot Motion Limiting Does Not Belong on the ESP Nodes

SYS-REQ-001: No wearable sensing node shall implement robot speed limits, acceleration limits, joint angle limits, workspace constraints, or any other robot-side safety enforcement.

**Rationale:**

1. **The node does not know the robot.** Sensing nodes are body-mounted appliances that measure human motion. They have no knowledge of robot joint configurations, current robot state, end-effector position, or actuator limits. Embedding robot-specific limits in firmware that lives on wearable sensing hardware creates a tight, incorrect coupling.

2. **Limits must be computed in robot space, not human body space.** Human arm motion in body-space does not have a simple static correspondence to robot joint space. The mapping is defined by the teleop kinematic model, which runs on the Jetson. Speed limits are meaningful only after the mapping is applied.

3. **Robot configurations may change.** If the robot's arm configuration is updated (e.g., joint replaced, workspace changed), firmware updates to 7 wearable nodes would be required — an untenable maintenance burden.

4. **Rate limiting on the sensing layer would corrupt the data contract.** The Jetson-side safety layer must see clean, unfiltered human intent. If the ESP nodes rate-limit or clamp their orientation output, the Jetson's safety layer receives a distorted view of human motion and cannot correctly compute appropriate robot motion.

5. **The sensing layer's job is truth, not policy.** Each node must report what the human body is doing as accurately and promptly as possible. All policy decisions (what the robot is allowed to do with that information) belong to the Jetson-side layers.

**SYS-REQ-002:** The sensing layer shall not introduce deliberate output rate limiting, clamping, or suppression of orientation changes on the basis of robot motion constraints. The only acceptable reason for a node to suppress output is a fault condition on the sensing node itself (see `06_runtime_health_monitoring_and_faults.md`).

---

## 11. Why Wearable Remounting Forces Session Calibration

Each wearable node is physically strapped to the operator's body. Unlike a fixed-mount sensor, the following conditions change between sessions or even between donning events:

1. **Strap tightness varies.** The sensor board may rotate relative to the body segment by several degrees depending on strap tension.

2. **Strap position varies.** Upper arm circumference and strap placement may shift the sensor's mounting point along the limb.

3. **Body position during attachment varies.** If the operator attaches the chest node while leaning forward, the node's initial orientation differs from an upright attachment.

4. **Operator is different session-to-session.** If multiple operators use the system, each operator's body geometry differs.

**Consequence:** The transform from sensor frame to body-segment frame (the "mounting transform") cannot be fixed at manufacturing time and stored permanently. It must be re-established each session.

**SYS-REQ-003:** A per-session calibration procedure is mandatory before any teleop session begins. The default session calibration method is a T-pose-based alignment. No teleoperation data may be acted upon by the robot before session calibration is declared valid.

**SYS-REQ-004:** Sensor calibration (gyro bias, accel scale, mag ellipsoid) and session calibration (mounting alignment) must be treated as separate engineering layers with separate persistence and invalidation rules. See `04_calibration_and_session_setup.md`.

---

## 12. Robot Context and CAN Interface

The downstream actuator platform uses mixed actuators controlled over CAN:
- **RobStride actuators:** CAN bus, phase-2 protocol spec
- **CubeMars actuators:** CAN bus, phase-2 protocol spec

The Jetson communicates with all actuators over CAN. The sensing layer (RS-485 to Jetson) is entirely separate from the actuator layer (Jetson to actuators over CAN). These are two independent communication systems on the Jetson with no shared bus or protocol.

**Critical failure response:** When the sensing layer declares CHEST_UNAVAILABLE, TRUNK_B_DOWN, or SYSTEM_FAULT, the Jetson executes a smooth safe-home return over CAN. Joint velocity is ramped to zero along a pre-defined safe trajectory. The sensing layer's role is to declare the fault clearly; the CAN layer's role is to execute the safe motion response. These responsibilities are strictly separated.

The sensing layer contract is designed so that:
- The Jetson's kinematic pipeline consumes quaternion + gyro from 7 nodes at 100 Hz
- Health flags (`QUATERNION_VALID`, `SESSION_CAL_VALID`, `FAULT_CLASS`) propagate cleanly to the CAN command generator as precondition gates
- A sensing fault immediately halts new CAN commands without requiring sensing-layer knowledge of actuator state

---

## 13. System-Level Requirements

| ID | Requirement | Category |
|---|---|---|
| SYS-REQ-001 | No sensing node shall implement robot-side motion limits or safety enforcement | HARD |
| SYS-REQ-002 | Sensing nodes shall not suppress or clamp orientation output for robot policy reasons | HARD |
| SYS-REQ-003 | A per-session calibration procedure (T-pose default) is mandatory before teleoperation | HARD |
| SYS-REQ-004 | Sensor calibration and session calibration are separate layers with separate persistence | HARD |
| SYS-REQ-005 | Quaternion (w, x, y, z) is the primary orientation output format | HARD |
| SYS-REQ-006 | Each packet shall carry a timestamp, sequence number, and health/validity flags | HARD |
| SYS-REQ-007 | The Jetson shall manage two independent RS-485 bus contexts | HARD |
| SYS-REQ-008 | Chest node data shall be usable by both left-arm and right-arm downstream consumers | HARD |
| SYS-REQ-009 | The system shall define distinct degraded modes for: single node failure, trunk failure, chest failure | HARD |
| SYS-REQ-010 | All nodes on both trunks shall respond only when polled by the Jetson master | HARD |
| SYS-REQ-011 | The sensing layer shall support degraded operation when magnetometer data is unreliable | HARD |
| SYS-REQ-012 | Each node shall persist sensor calibration data across power cycles | REQUIRED |
| SYS-REQ-013 | Node firmware shall be architecturally identical across all 7 nodes; semantic differentiation via stored configuration | REQUIRED |
| SYS-REQ-014 | Jetson ↔ actuator communication is over CAN; RS-485 is sensing only | HARD |
| SYS-REQ-015 | Chest loss, trunk B loss, or system fault shall trigger safe-home return over CAN | HARD |
| SYS-REQ-016 | End-to-end sensing latency shall be ≤ 50 ms typical, ≤ 80 ms worst-case | HARD |
| SYS-REQ-017 | Cross-trunk skew ≤ 8 ms target, > 15 ms invalid; thresholds are fixed in phase 1 | HARD |
| SYS-REQ-018 | IMU ↔ ESP interface is SPI; no I²C in production | HARD |

---

## 14. Assumptions and Open Questions

### Assumptions (require review)

| ID | Assumption |
|---|---|
| SYS-ASM-001 | The Jetson Orin Nano Super has at least two hardware UART interfaces available for independent RS-485 management |
| SYS-ASM-002 | RS-485 bus length per trunk is ≤ 10 m; no repeaters required |
| SYS-ASM-003 | Operating environment is not extreme-RF; RS-485 differential signaling is sufficient for noise rejection |
| SYS-ASM-004 | Node power is provided by a common wearable power supply; per-node power budget TBD |
| SYS-ASM-005 | The operator is stationary or slowly mobile during teleoperation; no high-vibration or high-shock environment |
| SYS-ASM-006 | Indoor operation; magnetic environment is heterogeneous but not adversarial (no permanent magnets near the nodes) |
| SYS-ASM-007 | A single operator body configuration is sufficient; multi-operator support does not need to be simultaneous |
| SYS-ASM-008 | The Jetson host clock is sufficiently stable for packet timestamping; microsecond-resolution arrival timestamps are achievable |

### Open Questions

The following questions were resolved in v2.0 and are no longer open:

| Former OQ | Resolution |
|---|---|
| End-to-end latency target | **Fixed:** ≤ 50 ms typical, ≤ 80 ms worst-case (SYS-REQ-016) |
| Cross-trunk temporal offset | **Fixed:** ≤ 8 ms target, 8–15 ms warning, > 15 ms invalid (SYS-REQ-017) |
| IMU ↔ ESP interface | **Fixed:** SPI only (SYS-REQ-018) |
| Actuator interface | **Fixed:** CAN (SYS-REQ-014) |
| Chest failure behavior | **Fixed:** Immediate halt + safe-home (SYS-REQ-015) |
| Polling rate | **Fixed:** 100 Hz per node (phase 1 baseline) |
| Cross-trunk sync strategy | **Fixed:** Nearest-valid-frame within 15 ms skew window; see `07_dual_rs485_network_architecture_and_bus_contract.md` |

**Remaining open questions (genuinely unresolved):**

| ID | Question | Risk |
|---|---|---|
| SYS-OQ-001 | Is absolute orientation accuracy (±N°) required, or only relative motion accuracy? | Medium — affects mag calibration stringency |
| SYS-OQ-002 | Is the Jetson time source free-running or externally synchronized? | Low — cross-trunk sync uses Jetson arrival timestamps regardless |
| SYS-OQ-003 | Can T-pose be operator-self-administered? | Low — affects UX design; not a functional requirement |
