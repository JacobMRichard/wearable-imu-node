# 06 — Runtime Health Monitoring and Faults
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

Health monitoring exists to qualify the trustworthiness of this contract. A valid packet is only valid if the status flags say it is.

---

## Table of Contents

1. [Architecture](#1-architecture)
2. [Per-Cycle Signal Checks](#2-per-cycle-signal-checks)
3. [Fault Class System](#3-fault-class-system)
4. [Status Bitfield (Production Packet)](#4-status-bitfield-production-packet)
5. [Diagnostic Health Counters](#5-diagnostic-health-counters)
6. [Node Behavior by Fault Class](#6-node-behavior-by-fault-class)
7. [Recalibration Triggers](#7-recalibration-triggers)
8. [How to Detect a Node That Is Alive but No Longer Trustworthy](#8-how-to-detect-a-node-that-is-alive-but-no-longer-trustworthy)
9. [How Chest-Node Degradation Differs from Arm-Node Degradation](#9-how-chest-node-degradation-differs-from-arm-node-degradation)
10. [Jetson-Side Health Aggregation](#10-jetson-side-health-aggregation)
11. [Safe-Home Response to Critical Sensing Failure](#11-safe-home-response-to-critical-sensing-failure)
12. [Requirements Summary](#12-requirements-summary)

---

## 1. Architecture

Health monitoring is **not a separate subsystem**. It is the continuous evaluation of sensor signal quality integrated into the acquisition and fusion pipeline. The result is the `status` bitfield in every production packet — 16 bits, always present, no extra packet overhead.

Node-side health monitoring responsibilities:

| Responsibility | Where it runs | Output |
|---|---|---|
| Per-cycle signal quality flags | imu_task (inline) | `status` bits 5–9 |
| Quaternion validity check | fusion_task (inline) | `status` bit 0 |
| Fault class state machine | imu_task (after per-cycle checks) | `status` bits 11–12 |
| Diagnostic counter increment | imu_task (low priority, inline) | Diagnostic block only |

Jetson-side health monitoring responsibilities:

| Responsibility | Where it runs |
|---|---|
| Per-node freshness check | Bus manager, every polling cycle |
| CRC failure rate tracking | Bus manager |
| Seq gap detection | Bus manager |
| Quaternion-rate vs. gyro consistency | Body-frame consumer |
| System-level state aggregation | System health manager |

The node does not monitor the Jetson. The Jetson does not need to tell the node it has been missed. The node is a sensing appliance; the Jetson is the arbiter of system health.

---

## 2. Per-Cycle Signal Checks

These checks run inline in the imu_task every acquisition cycle. They are intentionally lightweight: comparisons against thresholds, no complex computations.

### 2.1 Gyro Saturation

```c
bool gyro_sat = false;
for (int i = 0; i < 3; i++) {
    if (fabsf(gyro_raw_dps[i]) >= GYRO_SAT_THRESH_DPS) gyro_sat = true;
}
// GYRO_SAT_THRESH_DPS = 0.95 × FSR_DPS (e.g., 1900 dps at FSR=±2000 dps)
```

Set `GYRO_SATURATED` in status. Clamped gyro is still passed to fusion (transient saturation is a human motion feature, not a sensor failure). Sustained saturation (≥ 20 consecutive cycles) transitions to WARNING.

### 2.2 Accelerometer Norm Check

```c
float accel_norm = sqrtf(ax*ax + ay*ay + az*az);
bool accel_ok = (accel_norm >= 4.905f) && (accel_norm <= 19.62f);
// [0.5g, 2.0g] in m/s²
```

If `!accel_ok`: set `ACCEL_NORM_INVALID`. Exclude accel from Madgwick correction this cycle (gyro-only integration). Normal during fast motion — do not escalate to WARNING on a single cycle.

### 2.3 Magnetometer Norm Check

```c
float mag_norm = sqrtf(mx*mx + my*my + mz*mz);
float dev = fabsf(mag_norm - mag_norm_expected) / mag_norm_expected;
bool mag_ok = (dev <= 0.20f);  // 20% tolerance
```

`mag_norm_expected` is set at session start from the first valid settled magnetometer reading and stored in RAM. If `!mag_ok`: set `MAG_DISTURBANCE`. Exclude mag from fusion this cycle. Sustained (≥ 20 cycles): set `MAG_UNAVAILABLE` and force 6-axis mode for the remainder of the session.

HEALTH-REQ-001: `MAG_UNAVAILABLE` is a sticky flag. Once set during a session, it is not cleared until the next power cycle. Frequent mag disturbance → mag re-admission → disturbance again is more dangerous than sustained 6-axis operation.

### 2.4 dt Anomaly

```c
bool dt_ok = (dt >= DT_MIN) && (dt <= DT_MAX);
// DT_MIN = 2.5 ms; DT_MAX = 15 ms  (at f_acq = 200 Hz)
```

If `!dt_ok`: set `TIMING_ANOMALY`. Clamp dt for filter use. See `03_sampling_timing_and_node_processing.md`.

### 2.5 Post-Fusion Quaternion Check

After Madgwick update and normalization:

```c
bool q_ok = isfinite(q[0]) && isfinite(q[1]) && isfinite(q[2]) && isfinite(q[3]);
float norm = sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
q_ok = q_ok && (fabsf(norm - 1.0f) <= 0.01f);
```

If `!q_ok`: set `QUATERNION_VALID = 0`. Replace q with identity `[1,0,0,0]` in the packet. Attempt filter re-initialization on the next cycle. Three consecutive failures → FAULT.

---

## 3. Fault Class System

Fault class is a 2-bit field in the status bitfield (`FAULT_CLASS[1:0]`, bits 11–12).

| Value | Class | Meaning |
|---|---|---|
| 00 | NOMINAL | All checks passing; data trusted |
| 01 | WARNING | Minor transient condition; data still usable |
| 10 | DEGRADED | Sustained quality issue; data produced but not trusted |
| 11 | FAULT | Cannot produce trustworthy orientation; data invalid |

### Transition Rules

Transitions use consecutive-cycle counts, not sliding windows. This keeps the state machine simple and deterministic on the node.

**NOMINAL → WARNING:** Any per-cycle quality flag set for 1 cycle.

**WARNING → NOMINAL:** 50 consecutive cycles with no flags set.

**WARNING → DEGRADED:** Any single flag sustained for ≥ 20 consecutive cycles.

**DEGRADED → WARNING:** 50 consecutive cycles with no flags set.

**DEGRADED → FAULT:** Any of:
- Quaternion NaN/Inf on 3 consecutive cycles
- IMU SPI communication failure (WHO_AM_I mismatch or read timeout after 3 retries)
- `ACCEL_NORM_INVALID` sustained ≥ 100 consecutive cycles (sensor hardware failure, not dynamic motion)

**FAULT → RECALIBRATING:** Explicit reset command from Jetson (CMD=0x03, out of scope for packet spec but referenced here for completeness).

**FAULT → BOOT:** Watchdog timer expiry.

HEALTH-REQ-002: A node in FAULT shall continue responding to RS-485 polls with `QUATERNION_VALID = 0`, `FAULT_CLASS = 11`, and identity quaternion `[1,0,0,0]`. A faulted node that goes silent is indistinguishable from a dead node — the difference matters for diagnostics.

HEALTH-REQ-003: The FAULT_CLASS 2-bit field encodes the state; there is no separate `STATUS_FAULT` bit. The three bits from the original draft (`STATUS_WARNING`, `STATUS_DEGRADED`, `STATUS_FAULT`) are removed. `FAULT_CLASS` encodes all four states in 2 bits.

---

## 4. Status Bitfield (Production Packet)

See `08_packet_protocol_and_data_contract.md` Section 3 for the authoritative definition. Reproduced here for convenience:

| Bit | Name | Set when |
|---|---|---|
| 0 | `QUATERNION_VALID` | q passed NaN and norm checks; FAULT_CLASS ≤ WARNING |
| 1 | `FILTER_INITIALIZING` | Filter settling period not yet complete |
| 2 | `FUSION_9AXIS` | Magnetometer included in this cycle's fusion |
| 3 | `SESSION_CAL_VALID` | T-pose session calibration valid for this session |
| 4 | `SENSOR_CAL_VALID` | NVS sensor calibration CRC passed at boot |
| 5 | `GYRO_SATURATED` | Any gyro axis ≥ 95% of FSR this cycle |
| 6 | `ACCEL_NORM_INVALID` | Accel norm outside [0.5g, 2.0g] this cycle |
| 7 | `MAG_DISTURBANCE` | Mag norm deviation > 20% this cycle |
| 8 | `MAG_UNAVAILABLE` | Mag permanently excluded (sticky flag) |
| 9 | `TIMING_ANOMALY` | dt outside [2.5, 15 ms] this cycle |
| 10 | `RECAL_REQUESTED` | Node requesting session recalibration |
| 11–12 | `FAULT_CLASS[1:0]` | 00=NOMINAL 01=WARNING 10=DEGRADED 11=FAULT |
| 13–15 | — | Reserved; always 0 |

This 16-bit field is the complete health communication from node to Jetson during teleoperation. No additional per-counter metadata travels in the production packet.

---

## 5. Diagnostic Health Counters

Health counters are maintained inline by the imu_task at low overhead (integer increments, no blocking). They are transmitted only in the diagnostic packet (CMD=0x02 response, debug block). They are not consulted by the node's state machine in phase 1; they exist for characterization and debugging.

| Counter | Tracks | Units |
|---|---|---|
| `accel_invalid_pct` | Accel norm invalid in last 100 cycles | % (0–100) |
| `mag_disturbance_pct` | Mag disturbance in last 100 mag cycles | % (0–100) |
| `gyro_sat_count` | Gyro saturation events in last 100 cycles | count (0–100) |
| `timing_anomaly_count` | dt anomaly events in last 100 cycles | count (0–100) |
| `missed_sample_count` | IMU samples missed in last 100 expected | count (0–100) |
| `loop_overrun_count` | Acquisition loop overruns in last 100 cycles | count (0–100) |

**Implementation:** Each counter is a circular accumulator. Every 100 cycles the window resets. This is sufficient for the diagnostic use case (characterizing a node's steady-state health during bench sessions) without any runtime impact on the control loop.

HEALTH-REQ-004: Diagnostic counters shall not be used by the node state machine to trigger fault class transitions in phase 1. Transitions are driven solely by the per-cycle checks in Section 2. If a diagnostic counter is alarming, an engineer investigates it; the firmware does not act on it automatically.

---

## 6. Node Behavior by Fault Class

| Behavior | NOMINAL | WARNING | DEGRADED | FAULT |
|---|---|---|---|---|
| Respond to polls | Yes | Yes | Yes | Yes |
| Set QUATERNION_VALID | Yes | Yes (if q passes checks) | No | No |
| Set SESSION_CAL_VALID | If valid | If valid | No | No |
| Transmit q in packet | Current estimate | Current estimate | Identity [1,0,0,0] | Identity [1,0,0,0] |
| Run fusion filter | Yes | Yes | Yes | Attempt re-init |
| Set RECAL_REQUESTED | No | No | If strap slippage suspected | Yes |
| FAULT_CLASS bits | 00 | 01 | 10 | 11 |

HEALTH-REQ-005: In DEGRADED and FAULT, the node transmits identity quaternion `[1,0,0,0]` with `QUATERNION_VALID = 0`. The Jetson shall not interpret the identity quaternion as "sensor pointing in a valid direction" — it is a null value signaling invalid data. The Jetson uses `QUATERNION_VALID` to gate all quaternion consumption.

HEALTH-REQ-006: A node shall not go silent in any fault class. Silence and fault are different conditions; the Jetson's timeout mechanism handles silent nodes, while fault nodes communicate their condition explicitly.

---

## 7. Recalibration Triggers

The node sets `RECAL_REQUESTED` (bit 10) under the following conditions:

| Condition | Type |
|---|---|
| FAULT_CLASS = FAULT | Always |
| Quaternion step-change > 15° between consecutive cycles when gyro rate < 0.1 rad/s | Suggests strap slippage |
| `SENSOR_CAL_VALID = 0` at boot | Always |
| Explicit recalibration command from Jetson | Always |

When `RECAL_REQUESTED` is set:
- The Jetson shall pause teleop for the affected node (or the entire session if the node is NODE_CHEST).
- The operator shall be notified.
- The appropriate recalibration shall be initiated.

HEALTH-REQ-007: The Jetson checks `RECAL_REQUESTED` from all nodes on every polling cycle. A `RECAL_REQUESTED` from NODE_CHEST halts all teleop immediately and initiates the safe-home return sequence (see Section 11).

---

## 8. How to Detect a Node That Is Alive but No Longer Trustworthy

An electrically alive node that produces plausible-looking but incorrect quaternions is the most dangerous failure mode. The status bitfield addresses most cases, but the Jetson shall also perform two cross-checks that do not rely solely on the node's self-assessment:

### 8.1 Quaternion-Rate vs. Gyro Consistency

The angular velocity reported in `gyro_x/y/z` and the rate of change of the quaternion must agree:

```
q_dot_approx = 0.5 × q_prev ⊗ [0, ω_x, ω_y, ω_z]
q_dot_measured = (q_current - q_prev) / dt_poll

angle_mismatch = angular_distance(q_dot_approx, q_dot_measured) [deg/s]
if (angle_mismatch > CONSISTENCY_THRESHOLD && |ω| < LOW_RATE_THRESHOLD):
    flag node as CONSISTENCY_SUSPECT
```

Recommended thresholds: `CONSISTENCY_THRESHOLD = 30 deg/s`, `LOW_RATE_THRESHOLD = 0.5 rad/s`. A large angular change in the quaternion while the gyro reports low rotation rate is a strong indicator of either strap slippage or filter divergence.

### 8.2 Static Gravity Alignment

When `|gyro|` has been below `LOW_RATE_THRESHOLD` for ≥ 500 ms (stationary node), the gravity direction implied by the current quaternion should match the expected direction:

```
gravity_expected_world = [0, 0, 1]      // Z-up convention
gravity_from_q = q_rotate(q, [0,0,1])  // Rotate gravity into sensor frame
gravity_discrepancy = angle(gravity_from_q, accel_cal / |accel_cal|) [deg]
if (gravity_discrepancy > GRAVITY_THRESH):
    flag node as GRAVITY_INCONSISTENT
```

This requires the Jetson to have received a diagnostic packet (for `accel_cal`) at the start of the session to set the reference. It is a session-start calibration check, not a continuous runtime check. Recommended `GRAVITY_THRESH = 10°`.

HEALTH-REQ-008: The Jetson shall implement at minimum the quaternion-rate/gyro consistency check (8.1) as an alive-but-wrong detector running on every polling cycle. The gravity alignment check (8.2) shall run at session start and optionally at low-rate diagnostics intervals (1 Hz) using the most recent CMD=0x02 response.

---

## 9. How Chest-Node Degradation Differs from Arm-Node Degradation

### Arm Node Degradation

Impact is scoped to the affected arm segment. The kinematic chain above the degraded node remains valid; the chain below it (more distal segments) may be partially interpretable. The Jetson can continue single-arm or reduced-DOF operation.

| Degraded node | Robot impact |
|---|---|
| NODE_L_WRIST | Wrist/hand DOF unavailable; arm otherwise ok |
| NODE_L_FORE | Forearm and wrist DOF unavailable; upper arm ok |
| NODE_L_UPPER | Entire left arm unavailable |
| Any Trunk A node | Right arm and chest unaffected; Trunk B continues |

### Chest Node Degradation

Impact is system-wide. No arm orientation can be correctly interpreted without a valid chest reference. This is not a matter of degree — it is a categorical difference.

| Chest state | System consequence |
|---|---|
| WARNING | Data still valid; log and monitor |
| DEGRADED | CHEST_UNAVAILABLE; halt teleop; safe-home |
| FAULT | CHEST_UNAVAILABLE; halt teleop; safe-home |
| Timeout (> 100 ms) | CHEST_UNAVAILABLE; halt teleop; safe-home |

HEALTH-REQ-009: NODE_CHEST entering DEGRADED or FAULT, or timing out, triggers CHEST_UNAVAILABLE. CHEST_UNAVAILABLE immediately halts all teleop output from the Jetson. There is no grace period, no hold-last-valid chest orientation as a normal fallback, and no reduction to partial arm operation. Both arms halt because both depend on the chest reference.

HEALTH-REQ-010: A brief bounded window of chest data holding (≤ 50 ms) may be implemented as an optional conservative mechanism to absorb single dropped packets. This is a polling-rate artifact mitigation only — not a design strategy for sustained chest loss. If the chest is absent for more than 50 ms, CHEST_UNAVAILABLE is declared without further delay.

---

## 10. Jetson-Side Health Aggregation

System state is computed every polling cycle from per-node fault classes, trunk states, and chest validity:

```
if trunk_a == DOWN and trunk_b == DOWN          → SYSTEM_FAULT
elif trunk_b == DOWN                            → TRUNK_B_DOWN
elif trunk_a == DOWN                            → TRUNK_A_DOWN
elif not ChestRecord.valid                      → CHEST_UNAVAILABLE
elif session_cal != ALL_VALID                   → SESSION_NOT_CALIBRATED
elif any node FAULT_CLASS == FAULT              → SYSTEM_DEGRADED (arm) or CHEST_UNAVAILABLE (chest)
elif any node FAULT_CLASS == DEGRADED           → SYSTEM_DEGRADED
elif any node FAULT_CLASS == WARNING            → SYSTEM_WARNING
else                                            → SYSTEM_NOMINAL
```

HEALTH-REQ-011: System state shall be recomputed every polling cycle (every ~10 ms). It shall not be cached from a previous cycle without recomputation.

HEALTH-REQ-012: The system state is the gate for teleoperation. `SYSTEM_NOMINAL` and `SYSTEM_WARNING` permit teleop. All other states prohibit it.

**System state → teleop action table:**

| System State | Teleop Permitted | Robot Action |
|---|---|---|
| SYSTEM_NOMINAL | Yes | Normal operation |
| SYSTEM_WARNING | Yes | Continue with caution; log |
| SYSTEM_DEGRADED | No | Halt new commands; execute safe-home |
| CHEST_UNAVAILABLE | No | Halt new commands; execute safe-home |
| TRUNK_A_DOWN | No — left arm | Left arm: safe-home; right arm: operator decision |
| TRUNK_B_DOWN | No | All: execute safe-home |
| SYSTEM_FAULT | No | All: execute safe-home |
| SESSION_NOT_CALIBRATED | No | Maintain last position; await calibration |

---

## 11. Safe-Home Response to Critical Sensing Failure

When the Jetson declares CHEST_UNAVAILABLE, TRUNK_B_DOWN, or SYSTEM_FAULT, it shall execute a smooth robot safe-home return over CAN. The sensing layer's role in this process is to declare the fault clearly and immediately. The CAN-side execution is defined in the phase-2 safety specification.

**Sensing layer responsibilities:**
1. Declare the fault in the system state (CHEST_UNAVAILABLE, SYSTEM_FAULT, etc.) within one polling cycle of detection.
2. Continue attempting to poll all nodes (do not shut down sensing; recovery is possible).
3. Report the fault state clearly in logs with per-node status detail.

**Jetson CAN-layer responsibilities (phase 2):**
1. On fault declaration, cease sending new joint position or velocity commands.
2. Issue a smooth velocity-ramped safe-home trajectory over CAN to all actuators.
3. Monitor actuator feedback to confirm safe-home completion.
4. Maintain safe-home position until operator clears the fault and re-runs session calibration.

HEALTH-REQ-013: The sensing layer shall not generate or buffer CAN commands. Safe-home trajectory generation is a Jetson CAN-layer responsibility triggered by the sensing layer's fault declaration.

---

## 12. Requirements Summary

| ID | Requirement | Priority |
|---|---|---|
| HEALTH-REQ-001 | MAG_UNAVAILABLE is sticky per session | REQUIRED |
| HEALTH-REQ-002 | FAULT nodes continue responding to polls (do not go silent) | REQUIRED |
| HEALTH-REQ-003 | FAULT_CLASS 2-bit encoding used; no separate WARNING/DEGRADED/FAULT bits | REQUIRED |
| HEALTH-REQ-004 | Diagnostic counters not used by node state machine | REQUIRED |
| HEALTH-REQ-005 | DEGRADED/FAULT nodes transmit identity q with QUATERNION_VALID=0 | REQUIRED |
| HEALTH-REQ-006 | No fault class causes node silence | REQUIRED |
| HEALTH-REQ-007 | Jetson checks RECAL_REQUESTED every cycle; chest RECAL → halt + safe-home | REQUIRED |
| HEALTH-REQ-008 | Jetson implements q-rate/gyro consistency check | REQUIRED |
| HEALTH-REQ-009 | NODE_CHEST DEGRADED/FAULT/timeout → CHEST_UNAVAILABLE → halt + safe-home | REQUIRED |
| HEALTH-REQ-010 | Optional ≤ 50 ms chest hold window for dropped-packet tolerance only | OPTIONAL |
| HEALTH-REQ-011 | System state recomputed every polling cycle | REQUIRED |
| HEALTH-REQ-012 | SYSTEM_NOMINAL and SYSTEM_WARNING are the only states permitting teleop | REQUIRED |
| HEALTH-REQ-013 | Sensing layer does not generate CAN commands; safe-home is Jetson CAN-layer | REQUIRED |
