# Change Report: v1.0 → v2.0
## Wearable IMU Teleoperation Sensing Subsystem
### Date: 2026-04-03

---

## Summary

Version 2.0 converts the v1.0 architecture memo into a lean, phase-1 production-oriented specification. All architectural positions are now fixed decisions. Open questions are resolved or explicitly narrowed. Packet format is frozen. The spec is buildable.

---

## 1. Ambiguities Fixed

| Was ambiguous in v1.0 | Fixed in v2.0 |
|---|---|
| IMU ↔ ESP interface: "SPI recommended" | **SPI is mandatory.** I²C is not used. (SYS-REQ-018, NODE-REQ-001 revised) |
| Jetson ↔ actuators: unspecified | **CAN bus.** RobStride and CubeMars are both CAN. (SYS-REQ-014) |
| Chest failure behavior: "immediate halt" vs. "hold-last-valid" | **Immediate halt + safe-home over CAN.** Hold-last-valid is optional ≤ 50 ms dropout buffer only, not a fallback strategy. (HEALTH-REQ-009, NET-REQ-021) |
| Cross-trunk synchronization strategy: "nearest-valid-frame (suggested)" | **Fixed policy:** ≤ 8 ms target, 8–15 ms warning, > 15 ms invalid. Measured from Jetson arrival timestamps. (NET-REQ-018–020, PKT-REQ-032–033) |
| Chest freshness threshold: "open question" | **100 ms fixed.** (NET-REQ-021, PKT-REQ-030, CHEST_FRESHNESS_LIMIT_MS) |
| Node stale threshold: "50 ms suggested" | **50 ms fixed.** (PKT-REQ-023, STALE_THRESHOLD_MS) |
| Trunk timeout: "500 ms recommended" | **500 ms fixed.** (TRUNK_TIMEOUT_MS) |
| Polling rate: "100 Hz or possibly 200 Hz" | **100 Hz per node is the phase-1 baseline.** 200 Hz noted as future option, not required. |
| T-pose defined by "sensor pointing direction" | **T-pose is defined by body posture.** The operator achieves the body position; sensors measure it. (02 Section 8.1, 04 Section 5.5) |
| Safe-home: undefined | **Sensing layer declares fault; Jetson CAN layer executes safe-home.** Separation of concerns documented. (HEALTH-REQ-013, 06 Section 11) |

---

## 2. What Was Simplified or Removed

### Packet Format (08)

| Removed from always-on | Moved to |
|---|---|
| Accelerometer XYZ (12 bytes) | Diagnostic packet only (CMD=0x02) |
| Health counters block (8 bytes) | Diagnostic packet only |
| Temperature field (2 bytes) | Diagnostic packet only |
| Magnetometer XYZ (12 bytes) | Diagnostic packet only |
| `payload_flags` byte | Eliminated — production packet is fixed-size |
| `reserved[4]` block | Eliminated for now; future use via version increment |
| Separate STATUS_WARNING / STATUS_DEGRADED / STATUS_FAULT bits | Replaced by 2-bit `FAULT_CLASS[1:0]` field |

**Result:** Production packet reduced from 68–84 bytes (variable) to **48 bytes fixed**. Parser is simpler — no optional-field offset logic. CRC covers a fixed range.

### Node-Side Burden (03, 06)

| Removed from node | Reason |
|---|---|
| Sliding-window health counters driving state machine | Consecutive-cycle counters are simpler, more deterministic, and sufficient. Sliding windows are maintained only for diagnostic reporting. |
| Separate health_task | Health checks run inline in imu_task. No separate RTOS task needed. |
| Per-session mag norm persistence | mag_norm_expected set once at session start from first settled reading; no NVS required. |
| "Alive-but-wrong" detection on node | Jetson-side quaternion-rate/gyro consistency check is more informative and doesn't cost node CPU. |

### Spec Language (all files)

| Removed | Reason |
|---|---|
| "could," "may," "might consider," "alternative architecture" phrases | Not appropriate in a buildable spec. Replaced with definitive requirements or explicit "phase 2" deferrals. |
| Broad alternatives sections with multiple equal options | Kept only when a fallback is genuinely needed (Madgwick → Mahony if CPU budget exceeded). Everything else is a decision, not a menu. |
| "Future option" notes on already-decided items | Removed. |

---

## 3. Final Production Packet Contents

**Fixed 48-byte packet — transmitted on every CMD=0x01 poll.**

| Field | Size | Notes |
|---|---|---|
| start_byte (0xA5) | 1 byte | Sync |
| protocol_version (0x01) | 1 byte | Frozen at TEST-NODE-003 pass |
| trunk_id | 1 byte | 0=TrunkA, 1=TrunkB |
| node_id | 1 byte | 0x00–0x06 globally unique |
| timestamp_us | 8 bytes | uint64, node-local µs, monotonic |
| seq | 4 bytes | uint32, fusion-cycle counter |
| q_w, q_x, q_y, q_z | 16 bytes | float32×4, Hamilton, Z-up |
| gyro_x, gyro_y, gyro_z | 12 bytes | float32×3, rad/s, bias-corrected |
| status | 2 bytes | 16-bit bitfield (see below) |
| crc16 | 2 bytes | CRC-16/MODBUS over bytes 0–45 |
| **TOTAL** | **48 bytes** | |

**Status bitfield (16 bits):**

| Bits | Field | Meaning |
|---|---|---|
| 0 | QUATERNION_VALID | q passed sanity checks; FAULT_CLASS ≤ WARNING |
| 1 | FILTER_INITIALIZING | Filter settling; do not use for session cal or teleop |
| 2 | FUSION_9AXIS | Mag included this cycle |
| 3 | SESSION_CAL_VALID | T-pose calibration valid |
| 4 | SENSOR_CAL_VALID | NVS sensor cal CRC passed |
| 5 | GYRO_SATURATED | Any gyro axis ≥ 95% FSR |
| 6 | ACCEL_NORM_INVALID | Accel norm outside [0.5g, 2.0g] |
| 7 | MAG_DISTURBANCE | Mag norm deviation > 20% |
| 8 | MAG_UNAVAILABLE | Mag excluded permanently (sticky) |
| 9 | TIMING_ANOMALY | dt outside [2.5, 15 ms] |
| 10 | RECAL_REQUESTED | Node requesting session recalibration |
| 11–12 | FAULT_CLASS[1:0] | 00=NOMINAL 01=WARNING 10=DEGRADED 11=FAULT |
| 13–15 | — | Reserved; always 0 |

---

## 4. Final Debug/Diagnostic Packet Contents

**80-byte packet — transmitted only on CMD=0x02 poll. Not used during active teleoperation.**

Production header (48 bytes) + debug block (30 bytes) + CRC over all 78 bytes (2 bytes).

| Debug field | Size | Notes |
|---|---|---|
| accel_x, accel_y, accel_z | 12 bytes | float32×3, m/s² |
| mag_x, mag_y, mag_z | 12 bytes | float32×3, µT (0.0 if MAG_UNAVAILABLE) |
| accel_invalid_pct | 1 byte | % of last 100 cycles |
| mag_disturbance_pct | 1 byte | % of last 100 mag cycles |
| gyro_sat_count | 1 byte | count in last 100 cycles |
| timing_anomaly_count | 1 byte | count in last 100 cycles |
| missed_sample_count | 1 byte | count in last 100 expected |
| loop_overrun_count | 1 byte | count in last 100 cycles |
| temperature_x10 | 2 bytes | int16, 0.1°C units |

---

## 5. Remaining Truly Unavoidable Open Questions

These cannot be resolved by the sensing-layer team alone. They require input from mechanical, robotics, and CAN/actuator teams.

| ID | Question | Blocks |
|---|---|---|
| OQ-001 | Absolute vs. relative orientation accuracy requirement | Magnetometer calibration stringency |
| OQ-002 | Safe-home trajectory definition (joint path, velocity profile) | Phase-2 safety spec; CAN implementation |
| OQ-003 | RobStride and CubeMars CAN message format, update rate, command semantics | Phase-4 actuator interface specs |
| OQ-004 | Human-to-robot DOF mapping and teleop gain per joint | Phase-2 teleop mapping |
| OQ-005 | Robot kinematic model (DH parameters) | Phase-2 FK/IK |
| OQ-006 | Long-session yaw drift recalibration policy (threshold, procedure) | Phase-2 session management |

---

## 6. Validated Fixed Thresholds (No Longer Open)

| Parameter | Value | Source |
|---|---|---|
| Polling rate (phase 1) | 100 Hz per node | PROC-REQ-002 |
| NODE_CHEST polling rate | 200 Hz (2× arm rate) | NET-REQ-015 |
| RS-485 baud rate | 1 Mbps | NET-REQ-002 |
| Inter-frame gap (Trunk A) | 2 ms | NET-REQ-006 |
| Inter-frame gap (Trunk B) | 1 ms | NET-REQ-013 |
| Response timeout | 5 ms | NET-REQ-014 |
| Consecutive failures → ABSENT | 3 | NET-REQ-015 |
| Trunk timeout | 500 ms | TRUNK_TIMEOUT_MS |
| Node stale threshold | 50 ms | STALE_THRESHOLD_MS |
| Chest freshness limit | 100 ms | CHEST_FRESHNESS_LIMIT_MS |
| Cross-trunk skew — target | ≤ 8 ms | NET-REQ-018 |
| Cross-trunk skew — warning | 8–15 ms | NET-REQ-019 |
| Cross-trunk skew — invalid | > 15 ms | NET-REQ-019 |
| End-to-end latency — typical | ≤ 50 ms | SYS-REQ-016 |
| End-to-end latency — worst-case | ≤ 80 ms | SYS-REQ-016 |
| Madgwick beta (default) | 0.05 | FUSION-REQ-006 |
| Accel norm validity window | [0.5g, 2.0g] | FUSION-REQ-008 |
| Mag norm disturbance tolerance | ±20% | HEALTH-REQ-001 |
| dt anomaly clamp range | [2.5 ms, 15 ms] | PROC-REQ-006 |
| FAULT_CLASS hysteresis (worsen) | 20 consecutive cycles | PROC-REQ-012 |
| FAULT_CLASS hysteresis (recover) | 50 consecutive cycles | PROC-REQ-012 |
| T-pose settling wait | 3 s minimum | CAL-REQ-011 |
| T-pose averaging window | ≥ 1 s at poll rate | CAL-REQ-012 |
| Chest T-pose quaternion noise threshold | std_dev ≤ 0.01 | CAL-REQ-017 |
| Arm T-pose quaternion noise threshold | std_dev ≤ 0.02 | CAL-REQ-013 |
