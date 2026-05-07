# 09 — Node and Network State Machines
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [Node-Level State Machine](#2-node-level-state-machine)
3. [Per-Trunk Network State Machine](#3-per-trunk-network-state-machine)
4. [System-Level State Machine](#4-system-level-state-machine)
5. [Example Sequences](#5-example-sequences)
6. [Readiness Criteria for Beginning Valid Teleoperation](#6-readiness-criteria-for-beginning-valid-teleoperation)
7. [State Machine Requirements Summary](#7-state-machine-requirements-summary)

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

State machines govern when this output is valid, when it is withheld, and how the system recovers from faults.

---

## 1. Purpose and Scope

This document defines behavior of the sensing subsystem as formal state machines. Three levels are defined:

1. **Node-level:** The firmware state machine running on each XIAO ESP32-C3.
2. **Per-trunk network:** The Jetson-side bus manager state for each of the two RS-485 trunks.
3. **System-level:** The aggregate state of the complete sensing subsystem as seen by the teleop consumer.

State machine definitions include: states, entry conditions, exit conditions, allowed transitions, and recovery paths. All three levels interact: node states are reflected in packet status flags, trunk states aggregate node states, and the system state aggregates trunk states.

---

## 2. Node-Level State Machine

### 2.1 States

```
┌─────────────┐
│    BOOT     │  Power-on or watchdog reset
└──────┬──────┘
       │ Start sensor init
       ▼
┌─────────────┐
│ SENSOR_INIT │  Configuring ICM-20948 registers
└──────┬──────┘
       │ Success                 │ Failure (I²C/SPI timeout, no ACK)
       ▼                         ▼
┌─────────────┐           ┌──────────────┐
│  SELF_TEST  │           │    FAULT     │◄─── (also reachable from any state)
└──────┬──────┘           └──────┬───────┘
       │ Pass                    │ Explicit reset command or watchdog
       │ Fail ──────────────────►│
       ▼
┌─────────────────────────┐
│  WAIT_FOR_SESSION_CAL   │  Sensor cal loaded; fusion running; SESSION_CAL_PENDING
└──────┬──────────────────┘
       │ Jetson sends T-pose capture command; acceptance criteria met
       ▼
┌─────────────────────────┐
│   SESSION_CAL_VALID     │  T-pose complete; T_session valid in Jetson; streaming begins
│   (STREAMING/RESPONDING)│
└──────┬──────────────────┘
       │ Health degrades below WARNING threshold
       ▼
┌─────────────┐
│   DEGRADED  │  Data produced but quality reduced; QUATERNION_VALID may be 0
└──────┬──────┘
       │ Health recovers                │ Health worsens to FAULT threshold
       ▼                                ▼
┌─────────────────────────┐      ┌──────────────┐
│   SESSION_CAL_VALID     │      │    FAULT     │
│   (STREAMING/RESPONDING)│      └──────┬───────┘
└─────────────────────────┘             │ Recalibration command OR auto-recovery
                                         ▼
                                  ┌──────────────────┐
                                  │  RECALIBRATION   │  Awaiting T-pose re-run
                                  └──────┬───────────┘
                                         │ Success
                                         ▼
                                  ┌──────────────────┐
                                  │  WAIT_FOR_        │
                                  │  SESSION_CAL      │
                                  └──────────────────┘
```

### 2.2 State Definitions

#### BOOT
**Entry:** Power-on, hardware reset, watchdog timer reset.  
**Actions:** Initialize RTOS, load NVS (sensor_cal, node_config, mounting_meta), validate CRC on each. Assert DE=0 (receive mode).  
**Exit to SENSOR_INIT:** NVS loaded (valid or flagged invalid). Always exit regardless of NVS status.  
**Status flags:** All flags 0. No RS-485 response capability yet.

#### SENSOR_INIT
**Entry:** From BOOT.  
**Actions:** Initialize ICM-20948 via SPI/I²C. Configure accel/gyro FSR. Configure magnetometer continuous mode. Configure INT pin. Verify WHO_AM_I register (expected: 0xEA for ICM-20948).  
**Exit to SELF_TEST:** All register initializations succeeded; WHO_AM_I verified.  
**Exit to FAULT:** WHO_AM_I mismatch, SPI/I²C timeout after 3 retries, or any critical register write failure.  
**Duration:** ≤ 100 ms typical.

#### SELF_TEST
**Entry:** From SENSOR_INIT.  
**Actions:** Execute ICM-20948 hardware self-test (accel and gyro). Compare self-test response to factory trim values per datasheet procedure. Check self-test pass/fail flags.  
**Exit to WAIT_FOR_SESSION_CAL:** Self-test passes. Begin fusion filter initialization (tilt-based). Begin accepting RS-485 polls.  
**Exit to FAULT:** Self-test failure exceeds ±14% of factory trim (ICM-20948 self-test acceptance criterion).  
**Duration:** ≤ 500 ms.

STATE-REQ-001: The ICM-20948 hardware self-test shall be executed on every boot before any orientation data is produced. A self-test failure is a FAULT condition and shall be reported in the status flags.

#### WAIT_FOR_SESSION_CAL
**Entry:** From SELF_TEST (pass). From RECALIBRATION (after reset). From FAULT (after reset command and successful re-init).  
**Actions:**
- Fusion filter running continuously at f_acq.
- `FILTER_INITIALIZING` flag set until settling criterion met (see `05_orientation_estimation_and_fusion.md` Section 8).
- Responding to RS-485 polls with packets marked `SESSION_CAL_PENDING` (status bit 3 = 0).
- NOT sending QUATERNION_VALID = 1 during this state.
**Exit to SESSION_CAL_VALID (STREAMING):** Jetson sends T-pose capture command; node completes its role (hold still, provide data); Jetson declares session calibration accepted.  
**Exit to FAULT:** Sensor calibration CRC failed at boot and sensor is therefore untrusted.

#### SESSION_CAL_VALID / STREAMING / RESPONDING
**Entry:** From WAIT_FOR_SESSION_CAL after successful T-pose session calibration.  
**Actions:**
- Fusion running at f_acq.
- Responding to all RS-485 polls with fully valid packets.
- `SESSION_CAL_VALID` bit = 1.
- `QUATERNION_VALID` bit = 1 (if quaternion passes checks).
- Health monitoring running.  
**Exit to DEGRADED:** Any health metric crosses DEGRADED threshold.  
**Exit to FAULT:** Any FAULT-class health event.  
**Exit to WAIT_FOR_SESSION_CAL:** Jetson explicitly requests re-session-calibration, OR node detects strap slippage (RECAL_REQUESTED = 1).

#### DEGRADED
**Entry:** From STREAMING, when health crosses DEGRADED threshold (see `06_runtime_health_monitoring_and_faults.md` Section 4).  
**Actions:**
- Fusion continues.
- Responding to polls.
- `STATUS_DEGRADED` bit = 1.
- `QUATERNION_VALID` = 0.
- `RECAL_REQUESTED` may be set depending on cause.
**Exit to STREAMING:** Health recovers (all metrics below DEGRADED thresholds for ≥ 50 consecutive cycles).  
**Exit to FAULT:** Health worsens to FAULT level.

#### FAULT
**Entry:** From any state when FAULT-class event occurs (sensor comm failure, IMU self-test failure, repeated quaternion corruption).  
**Actions:**
- Continues responding to RS-485 polls.
- `STATUS_FAULT` = 1, `QUATERNION_VALID` = 0.
- Reports identity quaternion [1,0,0,0] or last known-good, clearly invalid.
- Sets `RECAL_REQUESTED` = 1.
**Exit to RECALIBRATION:** Explicit reset/recalibration command from Jetson.  
**Exit to BOOT:** Watchdog timer expiry (if recovery is not possible in software).

STATE-REQ-002: A node in FAULT state shall remain RS-485 responsive. The Jetson must be able to distinguish between a FAULT node and an absent node.

#### RECALIBRATION
**Entry:** From FAULT, when Jetson sends recalibration command. From STREAMING, when mid-session recal is requested.  
**Actions:**
- Attempts filter re-initialization.
- If sensor comm was the fault: retries ICM-20948 initialization.
- If filter diverged: re-initializes filter from tilt.
- Clears health counters.
**Exit to WAIT_FOR_SESSION_CAL:** Re-initialization succeeds.  
**Exit to FAULT:** Re-initialization fails (3 attempts).

---

## 3. Per-Trunk Network State Machine

Each of the two trunks (A and B) is managed by a separate Jetson Bus Manager with its own state machine.

### 3.1 States

```
┌──────────────────┐
│  TRUNK_STARTUP   │  Bus manager initialized; beginning discovery
└──────┬───────────┘
       │ Discovery sweep begins
       ▼
┌──────────────────┐
│ TRUNK_DISCOVERY  │  Polling each expected node ID for identity response
└──────┬───────────┘
       │ ≥ 1 node responds           │ 0 nodes respond after 3 sweeps
       ▼                              ▼
┌──────────────────┐          ┌──────────────────┐
│  TRUNK_ACTIVE    │          │   TRUNK_DOWN     │
│  (POLLING)       │          └──────┬───────────┘
└──────┬───────────┘                 │ Any node responds
       │ All expected nodes          │ to subsequent polls
       │ stop responding for         ▼
       │ > TRUNK_TIMEOUT_MS   ┌──────────────────┐
       ▼                       │ TRUNK_DISCOVERY  │ (re-entry)
┌──────────────────┐           └──────────────────┘
│  TRUNK_TIMEOUT   │
└──────┬───────────┘
       │ ≥ 1 node responds again
       ▼
┌──────────────────┐
│  TRUNK_RECOVERY  │  Verifying nodes re-joined; session cal status check
└──────┬───────────┘
       │ Session cal valid on all recovered nodes
       ▼
┌──────────────────┐
│  TRUNK_ACTIVE    │
└──────────────────┘
```

### 3.2 Trunk State Definitions

#### TRUNK_STARTUP
**Entry:** Jetson boot or explicit trunk restart.  
**Actions:** Initialize UART interface. Set baud rate. Assert failsafe termination (passive). Begin discovery.  
**Duration:** ≤ 50 ms hardware setup.

#### TRUNK_DISCOVERY
**Entry:** From TRUNK_STARTUP. From TRUNK_DOWN when activity detected.  
**Actions:** Send identity poll (CMD=0x00) to each expected node ID in sequence (3 sweeps × 3 or 4 IDs). Record responding nodes. Build node presence table.  
**Exit to TRUNK_ACTIVE:** ≥ 1 expected node has responded.  
**Exit to TRUNK_DOWN:** 0 expected nodes respond after 3 × (number of expected nodes) poll attempts.

NET-STATE-REQ-001: Trunk discovery shall be non-blocking. If Trunk A takes longer to discover nodes, Trunk B proceeds independently and vice versa.

#### TRUNK_ACTIVE (POLLING)
**Entry:** From TRUNK_DISCOVERY when ≥ 1 node present. From TRUNK_RECOVERY after session cal verification.  
**Actions:**
- Execute round-robin polling schedule at configured rate.
- Process responses: validate CRC, update node health tables, update shared data structures (especially chest data).
- Monitor per-node poll timeouts.
- Declare individual nodes ABSENT/TIMEOUT as needed.
- Continue polling even if some individual nodes are in FAULT or ABSENT state (attempt recovery).
**Exit to TRUNK_TIMEOUT:** All expected nodes on this trunk have been non-responsive for > TRUNK_TIMEOUT_MS.  
**Transition note:** Individual node failures do NOT cause trunk state transition; only all-node failure does.

#### TRUNK_TIMEOUT
**Entry:** From TRUNK_ACTIVE when all nodes unresponsive > TRUNK_TIMEOUT_MS.  
**Actions:** Log TRUNK_TIMEOUT event. Cease polling. Wait for bus activity. Optionally: send periodic probe polls to check for recovery.  
**Exit to TRUNK_DISCOVERY:** Any node responds to a probe poll.

#### TRUNK_RECOVERY
**Entry:** From TRUNK_TIMEOUT when any node re-responds.  
**Actions:** Run full discovery sweep on this trunk. Verify session calibration status of all recovered nodes. Nodes that power-cycled during the outage will be in WAIT_FOR_SESSION_CAL state.  
**Exit to TRUNK_ACTIVE:** All recoverable nodes confirmed present; session cal status noted (may need full recal).

#### TRUNK_DOWN (Permanent)
**Entry:** From TRUNK_DISCOVERY when 0 nodes found after full sweeps.  
**Actions:** Log TRUNK_DOWN. Notify system state machine. Continue periodic discovery probes.  
**Exit:** Only via TRUNK_DISCOVERY on any node response.

---

## 4. System-Level State Machine

The system-level state machine aggregates the trunk states, node states, chest node state, and session calibration status.

### 4.1 States

| State | Description | Teleop Allowed |
|---|---|---|
| `SYSTEM_STARTUP` | System booting; trunk discovery in progress | No |
| `SESSION_NOT_CALIBRATED` | Both trunks active; T-pose not yet performed this session | No |
| `SESSION_CAL_IN_PROGRESS` | T-pose capture in progress | No |
| `SESSION_CAL_FAILED` | T-pose acceptance criteria not met | No |
| `SYSTEM_NOMINAL` | All 7 nodes streaming, session cal valid, all NOMINAL | Yes |
| `SYSTEM_WARNING` | All nodes streaming; ≥ 1 node in WARNING | Yes (caution) |
| `SYSTEM_DEGRADED` | ≥ 1 arm node DEGRADED or FAULT; chest NOMINAL/WARNING | Operator decision |
| `CHEST_UNAVAILABLE` | NODE_CHEST FAULT, absent, or timed out (> 100 ms) | No — halt teleop + safe-home over CAN |
| `TRUNK_A_DOWN` | All Trunk A nodes unresponsive | Left arm halted; right arm ok |
| `TRUNK_B_DOWN` | All Trunk B nodes unresponsive (includes chest) | No — halt teleop + safe-home over CAN |
| `SYSTEM_FAULT` | Both trunks down or unrecoverable condition | No — halt teleop + safe-home over CAN |

### 4.2 Transition Logic

```
// Evaluated every polling cycle on Jetson:

if (trunk_a_state == DOWN && trunk_b_state == DOWN):
    → SYSTEM_FAULT

else if (trunk_b_state == DOWN):
    → TRUNK_B_DOWN

else if (trunk_a_state == DOWN):
    → TRUNK_A_DOWN

else if (chest_state == FAULT || chest_timeout):
    → CHEST_UNAVAILABLE

else if (session_cal_status != ALL_VALID):
    → SESSION_NOT_CALIBRATED (or CAL_IN_PROGRESS or CAL_FAILED)

else if (any_node_fault_class == FAULT):
    if (node_is_chest):
        → CHEST_UNAVAILABLE
    else:
        → SYSTEM_DEGRADED

else if (any_node_fault_class == DEGRADED):
    → SYSTEM_DEGRADED

else if (any_node_fault_class == WARNING):
    → SYSTEM_WARNING

else:
    → SYSTEM_NOMINAL
```

STATE-REQ-003: The system state shall be recomputed on every Jetson polling cycle (every ~10 ms at 100 Hz). It shall not be cached from a previous cycle without recomputation.

---

## 5. Example Sequences

### 5.1 Clean Startup Sequence

```
T+0.0s   Power all 7 nodes and Jetson
T+0.1s   Each node: BOOT → SENSOR_INIT → SELF_TEST → WAIT_FOR_SESSION_CAL
T+0.3s   Jetson: TRUNK_STARTUP (A and B simultaneously)
T+0.5s   Jetson: TRUNK_DISCOVERY (A and B) — sends identity polls
T+0.8s   All 7 nodes respond to identity polls
T+0.9s   Both trunks: TRUNK_DISCOVERY → TRUNK_ACTIVE
T+1.0s   System: SYSTEM_STARTUP → SESSION_NOT_CALIBRATED
T+1.0s   All nodes: fusion settling (FILTER_INITIALIZING set)
T+3.0s   All nodes: settling complete; FILTER_INITIALIZING cleared
T+3.0s   Operator assumes T-pose
T+3.5s   Jetson: initiates SESSION_CAL_IN_PROGRESS
T+6.5s   Jetson: 3s settle wait + 2s averaging complete
T+6.5s   Jetson: acceptance criteria checked → all pass
T+6.5s   System: → SYSTEM_NOMINAL; teleop enabled
```

### 5.2 Failed Session Calibration

```
T+3.0s   Operator assumes T-pose (arm slightly bent at elbow)
T+6.5s   Jetson: averages T-pose data
T+6.5s   Acceptance check: NODE_L_FORE quaternion noise std_dev = 0.045 > 0.020 threshold
         AND gyro_mag during capture = 0.09 rad/s > 0.05 rad/s threshold
T+6.5s   System: → SESSION_CAL_FAILED
         Report: "NODE_L_FORE failed: pose unstable (gyro 0.09 rad/s during capture)"
T+6.5s   Operator corrected; attempts T-pose again
T+10.0s  Second attempt: all acceptance criteria met
T+10.0s  System: → SYSTEM_NOMINAL
```

### 5.3 Single Node Timeout Mid-Session

```
T+60.0s  NODE_L_FORE strap loosens; node shifts; brief bus contention from DE not released cleanly
T+60.1s  NODE_L_FORE: STREAMING → DEGRADED (timing anomalies detected) → FAULT (within 50 cycles)
T+60.2s  Jetson Trunk A Bus Manager: poll to NODE_L_FORE → timeout (node not responding)
T+60.5s  After 3 consecutive timeouts: NODE_L_FORE declared ABSENT
T+60.5s  System state: → SYSTEM_DEGRADED
         Teleop consumer notified: left forearm data invalid
T+60.5s  Operator pauses; adjusts strap
T+61.0s  NODE_L_FORE responds to next poll (rebooted after watchdog)
         NODE_L_FORE: in WAIT_FOR_SESSION_CAL (power cycle cleared session cal)
T+61.0s  System: → SESSION_NOT_CALIBRATED (one node lost session cal)
T+61.0s  Operator re-runs T-pose
T+65.0s  T-pose accepted; System: → SYSTEM_NOMINAL; teleop resumes
```

### 5.4 Trunk A (Left Arm) Failure

```
T+90.0s  Left arm RS-485 cable connector partially disconnects
T+90.1s  All 3 Trunk A nodes stop responding
T+90.6s  TRUNK_A_DOWN declared (500 ms trunk timeout)
T+90.6s  System: → TRUNK_A_DOWN
         Teleop: left arm halted; right arm and chest continue on Trunk B
T+90.6s  Operator notified: "Left trunk failure — check RS-485 cable"
T+92.0s  Operator reconnects cable
T+92.1s  Trunk A Bus Manager detects activity → TRUNK_DISCOVERY → TRUNK_ACTIVE
T+92.2s  NODE_L_UPPER, NODE_L_FORE, NODE_L_WRIST respond to discovery
         All in WAIT_FOR_SESSION_CAL (rebooted during disconnect)
T+92.2s  System: → SESSION_NOT_CALIBRATED
T+92.5s  Full T-pose re-run for all 7 nodes (Trunk B nodes were still streaming)
T+96.5s  T-pose accepted; System: → SYSTEM_NOMINAL
```

### 5.5 Trunk B (Right + Chest) Failure

```
T+120.0s Right arm RS-485 cable failure
T+120.1s All 4 Trunk B nodes (including NODE_CHEST) stop responding
T+120.6s TRUNK_B_DOWN declared
T+120.6s System: → TRUNK_B_DOWN
         ALL teleop immediately halted (chest reference lost)
         Trunk A left arm nodes still streaming but unusable without chest reference
T+120.6s Operator notified: "Right/chest trunk failure — teleop halted"
T+123.0s Cable repaired; Trunk B nodes recover
T+123.1s System: → SESSION_NOT_CALIBRATED (all Trunk B nodes need session cal)
T+127.0s Full T-pose; System: → SYSTEM_NOMINAL
```

### 5.6 Chest Timeout With Right-Arm Nodes Still Alive

```
T+150.0s NODE_CHEST enters FAULT state (filter divergence after 3 failed re-inits)
         NODE_CHEST still responding to polls but QUATERNION_VALID = 0
T+150.0s Jetson: chest_quaternion_valid = false
T+150.0s chest_last_valid_age increments past CHEST_TIMEOUT_MS (100 ms)
T+150.1s System: → CHEST_UNAVAILABLE
         All teleop halted; right arm nodes still streaming; left arm still streaming
         None are usable without valid chest reference
T+150.1s Operator notified: "Chest node fault — recalibration required"
T+150.5s NODE_CHEST: FAULT → RECALIBRATION (reset command issued)
         NODE_CHEST: re-init succeeds → WAIT_FOR_SESSION_CAL
T+151.0s System: → SESSION_NOT_CALIBRATED
T+155.0s Full T-pose; System: → SYSTEM_NOMINAL
```

### 5.7 One Trunk Alive While the Other Is Down

```
Scenario: Trunk A cable permanently broken (long-session damage)
Trunk A: TRUNK_A_DOWN
Trunk B: TRUNK_ACTIVE (chest + right arm streaming normally)

System: → TRUNK_A_DOWN

Operational meaning:
  - Right arm teleoperation IS possible (chest + right arm data valid)
  - Left arm teleoperation IS NOT possible (no left arm data)
  - Session calibration was completed before the failure for the right arm nodes
  - Teleop consumer can operate right arm only, with teleop scope reduced to right arm

This is a valid partial-operation mode. The teleop consumer decides whether to:
  (a) Continue right-arm-only teleoperation
  (b) Halt until left arm is restored
  (c) Flag operator for manual inspection

The sensing layer shall not make this decision; it shall accurately report TRUNK_A_DOWN and allow the teleop consumer to implement policy.
```

---

## 6. Readiness Criteria for Beginning Valid Teleoperation

The following conditions must ALL be simultaneously true before the Jetson enables teleoperation:

| # | Criterion | Check |
|---|---|---|
| 1 | Both trunks in TRUNK_ACTIVE state | `trunk_a_state == ACTIVE && trunk_b_state == ACTIVE` |
| 2 | All 7 expected nodes discovered and present | `node_table.all_present == true` |
| 3 | All 7 nodes report `SENSOR_CAL_VALID` = 1 | `all_nodes.status.SENSOR_CAL_VALID == 1` |
| 4 | All 7 nodes report `SESSION_CAL_VALID` = 1 | `all_nodes.status.SESSION_CAL_VALID == 1` |
| 5 | All 7 nodes have `FILTER_INITIALIZING` = 0 | `all_nodes.status.FILTER_INITIALIZING == 0` |
| 6 | All 7 nodes have `QUATERNION_VALID` = 1 | `all_nodes.status.QUATERNION_VALID == 1` |
| 7 | NODE_CHEST specifically is in NOMINAL or WARNING state | `chest_fault_class <= WARNING` |
| 8 | NODE_CHEST freshness_ok = true | `chest_last_valid_age_ms < CHEST_TIMEOUT_MS` |
| 9 | System state is SYSTEM_NOMINAL or SYSTEM_WARNING | `system_state <= SYSTEM_WARNING` |
| 10 | All node fault classes are NOMINAL or WARNING | `max_fault_class <= WARNING` |

STATE-REQ-004: These 10 readiness criteria shall be implemented as an explicit precondition gate in the Jetson teleop consumer. No teleoperation data path shall be opened until all 10 criteria are simultaneously satisfied.

STATE-REQ-005: The readiness check shall be re-evaluated on every processing cycle once teleop is active. If any criterion becomes false during active teleop, the teleop consumer shall be notified immediately and appropriate safety actions shall be taken.

---

## 7. State Machine Requirements Summary

| ID | Requirement | Priority |
|---|---|---|
| STATE-REQ-001 | ICM-20948 hardware self-test on every boot | REQUIRED |
| STATE-REQ-002 | FAULT nodes remain RS-485 responsive | REQUIRED |
| STATE-REQ-003 | System state recomputed every polling cycle | REQUIRED |
| STATE-REQ-004 | 10-criterion readiness gate before teleop enabled | REQUIRED |
| STATE-REQ-005 | Readiness criteria re-evaluated every cycle during active teleop | REQUIRED |
| NET-STATE-REQ-001 | Trunk discovery non-blocking between trunks | REQUIRED |
