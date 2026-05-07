# 03 — Sampling, Timing, and Node Processing
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

---

## Table of Contents

1. [Node Data-Path Pipeline](#1-node-data-path-pipeline)
2. [Rate Targets](#2-rate-targets)
3. [Timing Budget](#3-timing-budget)
4. [dt Definition and Management](#4-dt-definition-and-management)
5. [Timestamp and Sequence Number Requirements](#5-timestamp-and-sequence-number-requirements)
6. [Stale-Data, Overrun, and Missed-Sample Detection](#6-stale-data-overrun-and-missed-sample-detection)
7. [Determinism Requirements](#7-determinism-requirements)
8. [What the Node Computes — and What It Does Not](#8-what-the-node-computes--and-what-it-does-not)
9. [Why Raw IMU Data Is Not the Correct Contract](#9-why-raw-imu-data-is-not-the-correct-contract)
10. [Why Node Timing Discipline Matters More in a Split-Trunk System](#10-why-node-timing-discipline-matters-more-in-a-split-trunk-system)
11. [Requirements Summary](#11-requirements-summary)

---

## 1. Node Data-Path Pipeline

```
① SPI BURST READ  (IMU acquisition task — highest priority)
   ICM-20948 data-ready INT fires at f_acq (200 Hz)
   Burst read: ACCEL_XYZ + GYRO_XYZ + TEMP (14 bytes, one SPI transaction)
   Mag read: AK09916 data (8 bytes, at f_mag = 50 Hz)
   Capture timestamp: t_sample = esp_timer_get_time()   ← immediately after read

② UNIT CONVERSION
   accel_raw → accel_SI [m/s²]    using configured FSR
   gyro_raw  → gyro_rad [rad/s]   using configured FSR
   mag_raw   → mag_uT [µT]        using AK09916 sensitivity

③ SENSOR CALIBRATION CORRECTION
   accel_cal = (accel_SI − accel_offset) × accel_scale
   gyro_cal  = gyro_rad − gyro_bias
   mag_cal   = soft_iron_matrix × (mag_uT − hard_iron)
   (All values loaded from NVS at boot; not recomputed mid-session)

④ QUALITY CHECKS  (lightweight, per-cycle)
   Gyro saturation:    |gyro_raw_dps| ≥ 0.95 × FSR_DPS → set GYRO_SATURATED
   Accel norm:         |accel_cal| outside [4.905, 19.62] m/s² → set ACCEL_NORM_INVALID
   Mag norm:           |mag_cal| deviates > 20% from expected → set MAG_DISTURBANCE
   NaN/Inf:            any input field → set FAULT; clamp to 0.0
   dt range:           outside [0.5×, 3.0×] nominal → set TIMING_ANOMALY

⑤ MADGWICK FUSION  (fusion task)
   Inputs: gyro_cal, accel_cal (if norm valid), mag_cal (if not disturbance)
   dt:     (t_sample − t_prev_sample) / 1e6  seconds
   Output: unit quaternion q[w,x,y,z]  (F_world → F_sensor)
   Mode:   9-axis if mag valid; 6-axis if mag excluded this cycle
   Post:   normalize q; check |q| ∈ [0.99, 1.01]; NaN check

⑥ PACKETIZATION
   Assemble 46-byte body (bytes 0–45 per protocol)
   Append CRC-16/MODBUS over bytes 0–45
   Hold in tx_buffer; overwritten each cycle by newest result
   (Only the latest quaternion is ever transmitted; no queue)

⑦ RS-485 RESPOND  (comm task, on valid poll receipt)
   Assert DE=1
   Write tx_buffer to UART TX FIFO
   Await TXFIFO_EMPTY interrupt
   De-assert DE=0
```

The pipeline is linear and data flows in one direction. There is no feedback from the comm task to the fusion task, and no lateral data sharing with other nodes.

---

## 2. Rate Targets

| Rate | Symbol | Value | Notes |
|---|---|---|---|
| Accel + gyro acquisition | `f_acq` | **200 Hz** | INT-driven from ICM-20948 |
| Magnetometer acquisition | `f_mag` | **50 Hz** | AK09916 hardware constraint; every 4th accel cycle |
| Fusion update | `f_fusion` | **200 Hz** | One fusion call per accel acquisition |
| Jetson polling rate (per node) | `f_poll` | **100 Hz** | Controlled by Jetson master |

PROC-REQ-001: `f_fusion` shall equal `f_acq`. Fusion is called once per acquisition; calling it faster than data arrives adds no information and wastes CPU.

PROC-REQ-002: `f_poll` is set by the Jetson polling schedule. The node's fusion runs independently at `f_acq` regardless of polling rate. When polled, the node returns the most recently fused quaternion. No history is queued.

**100 Hz polling as phase-1 baseline:** At 100 Hz polling and 200 Hz fusion, the Jetson receives every other fusion result (nominal seq gap ≈ 2). This gives a 10 ms data refresh rate and meets the ≤ 80 ms worst-case latency target. 200 Hz polling is a future option if wrist-heavy tasks reveal insufficient responsiveness; it is not required for phase 1.

---

## 3. Timing Budget

### 3.1 Per-Cycle Processing (at 200 Hz, dt_nominal = 5000 µs)

| Stage | Duration (estimated) |
|---|---|
| IMU INT latency (RTOS wakeup) | 2–5 µs |
| SPI burst read 14 bytes at 7 MHz | ~16 µs |
| SPI mag read 8 bytes (every 4th cycle) | ~10 µs |
| Unit conversion (9 axes, SW float) | ~5 µs |
| Calibration correction (bias, scale, 3×3 matrix) | ~20 µs |
| Quality checks (norm, saturation, NaN) | ~5 µs |
| Madgwick update (9-axis) | ~100–150 µs |
| Quaternion normalize + NaN check | ~5 µs |
| Packetization + CRC | ~10 µs |
| **Total processing per cycle** | **~165–220 µs** |
| **Remaining budget at 5000 µs** | **~4780–4835 µs** |

PROC-REQ-003: Total processing per acquisition cycle shall not exceed 800 µs (16% of the 5000 µs budget). This leaves ample margin for FreeRTOS scheduling overhead, RS-485 communication, and potential task jitter.

### 3.2 RS-485 Response Time (at 1 Mbps, production packet 48 bytes)

| Stage | Duration |
|---|---|
| Poll receive (6 bytes at 1 Mbps) | ~48 µs |
| Poll CRC check + address filter | ~3 µs |
| DE assert + UART TX (48 bytes at 1 Mbps) | ~384 µs |
| DE de-assert (TXFIFO_EMPTY interrupt) | ~2 µs |
| **Total node response time** | **~437 µs** |

At this rate, each poll+response transaction completes in well under 1 ms. This confirms the 100 Hz per-node polling schedule is achievable on both trunks with the 1 Mbps baud rate.

### 3.3 FreeRTOS Task Structure

| Task | Priority | Wake Trigger | Stack |
|---|---|---|---|
| `imu_task` | 5 (highest) | ICM-20948 INT | 2 KB |
| `fusion_task` | 4 | Queue from imu_task | 4 KB |
| `comm_task` | 3 | UART RX interrupt | 2 KB |
| `idle_task` | 0 | Background | — |

A separate health monitoring task is not used. Health counters (used only in diagnostic mode) are updated inline by the imu_task and fusion_task in a lightweight manner that does not affect timing. The status bitfield is updated as part of step ④ above.

PROC-REQ-004: The imu_task and fusion_task shall never be preempted by the comm_task. A missed IMU sample due to RS-485 response handling is a firmware design error.

---

## 4. dt Definition and Management

`dt` is the time elapsed between the previous and current accel/gyro sample acquisitions, used as the integration step in the Madgwick filter.

```c
uint64_t t_now = esp_timer_get_time();  // µs
float dt = (t_now - t_prev) * 1e-6f;   // seconds
t_prev = t_now;
```

PROC-REQ-005: `dt` shall be computed from hardware timer captures (`esp_timer_get_time()`), not from the nominal rate value `1/f_acq`. Interrupt latency jitter of ±50 µs is normal and must be absorbed by accurate dt measurement.

PROC-REQ-006: `dt` shall be clamped before use in the filter:
- Minimum: `0.5 / f_acq` = 2.5 ms (prevents near-zero or negative dt from double-fires)
- Maximum: `3.0 / f_acq` = 15 ms (prevents filter instability after missed cycles)

If the raw dt falls outside this range, set `TIMING_ANOMALY` and use the clamped value.

PROC-REQ-007: `esp_timer_get_time()` provides a 64-bit monotonic microsecond counter from boot. It shall never be reset or adjusted mid-session. Node timestamps are therefore session-relative, not wall-clock-synchronized.

---

## 5. Timestamp and Sequence Number Requirements

### 5.1 Timestamp

PROC-REQ-008: `timestamp_us` in the packet is `t_sample` captured in step ① immediately after the SPI burst read completes. It is not the time of packet transmission (which occurs later, when the comm_task responds to a poll). The gap between sample capture and packet transmission is at most one poll interval (10 ms at 100 Hz).

PROC-REQ-009: The timestamp is 64-bit (`uint64`) to avoid wraparound within any practical session or device lifetime.

### 5.2 Sequence Number

PROC-REQ-010: `seq` increments by 1 each fusion cycle, unconditionally. It does not reset between polls. It resets to 0 only on power cycle.

PROC-REQ-011: The Jetson uses `seq` to detect dropped packets. A gap of ≈ `f_fusion / f_poll` (≈ 2 at 200/100 Hz) between consecutively received packets is normal. A gap exceeding 10 indicates more than 50 ms of missed data — a fault event.

---

## 6. Stale-Data, Overrun, and Missed-Sample Detection

### 6.1 What the Node Detects

Nodes detect the following lightweight per-cycle conditions and encode them in the status bitfield:

| Condition | Detection | Status bit |
|---|---|---|
| dt outside [2.5, 15 ms] | Per-cycle dt check | `TIMING_ANOMALY` |
| Gyro axis ≥ 95% of FSR | Per-cycle comparison | `GYRO_SATURATED` |
| Accel norm outside [0.5g, 2.0g] | Per-cycle norm | `ACCEL_NORM_INVALID` |
| Mag norm deviation > 20% | Per-mag-cycle norm | `MAG_DISTURBANCE` |

The node does **not** maintain running-window percentage counters in the status bitfield. Those counters exist only in the diagnostic packet debug block and are updated at low priority. They do not appear in the production packet and do not influence the node state machine in phase 1 beyond what the per-cycle bits already encode.

### 6.2 Fault Class Transitions

FAULT_CLASS transitions are driven by sustained per-cycle events:

| Transition | Trigger |
|---|---|
| NOMINAL → WARNING | Any single-cycle flag set (except TIMING_ANOMALY in isolation) |
| WARNING → DEGRADED | Any flag sustained for ≥ 20 consecutive cycles |
| DEGRADED → FAULT | Quaternion NaN/Inf; IMU comm failure; 3 failed re-inits |
| FAULT → RECALIBRATING | Explicit Jetson reset command |

PROC-REQ-012: FAULT_CLASS transitions shall use consecutive-cycle counts only (not sliding windows). A node in DEGRADED shall return to WARNING after 50 consecutive clean cycles (no flags set). A node in WARNING shall return to NOMINAL after 50 consecutive clean cycles. This hysteresis prevents thrashing.

### 6.3 What the Jetson Detects

Stale and missed-packet detection is a Jetson responsibility, not a node responsibility. The node provides `timestamp_us` and `seq`; the Jetson uses these to:
- Detect node silence (freshness timeout)
- Detect packet loss (seq gaps)
- Detect bus latency anomalies

The node shall not attempt to detect its own absence from the bus.

---

## 7. Determinism Requirements

PROC-REQ-013: At steady state, the node firmware shall behave deterministically: fixed sensor inputs produce fixed quaternion and status outputs. Non-deterministic behavior (variable dt from task scheduling, race conditions on the quaternion buffer) is a firmware defect.

PROC-REQ-014: The comm_task shall read from a double-buffered or mutex-protected quaternion snapshot. The fusion_task shall write the snapshot atomically after each filter update. The comm_task shall never read a partially updated quaternion.

PROC-REQ-015: NVS reads shall occur only at boot. No NVS access shall occur during the acquisition or fusion tasks during normal operation. Calibration values shall be cached in RAM at boot.

PROC-REQ-016: Floating-point exceptions shall not be allowed to propagate. After each Madgwick update, check all four quaternion components for NaN and Inf. On detection: set `FAULT_CLASS = FAULT`, set quaternion to identity `[1,0,0,0]`, set `QUATERNION_VALID = 0`, and attempt re-initialization.

---

## 8. What the Node Computes — and What It Does Not

### In Scope for Each Node

| Computation |
|---|
| SPI register reads from ICM-20948 |
| Raw-to-SI unit conversion |
| Gyro bias subtraction, accel offset/scale, mag hard/soft iron correction |
| Per-cycle quality flag generation |
| Madgwick AHRS filter (6-axis or 9-axis based on mag quality) |
| Quaternion normalization and NaN check |
| 48-byte production packet assembly and CRC |
| RS-485 half-duplex direction control and polled response |
| Diagnostic block assembly (accel, mag, counters, temperature) on CMD=0x02 only |

### Explicitly Out of Scope for Each Node

| Forbidden Computation | Reason |
|---|---|
| Mounting transform application | Session-specific; stored and applied on Jetson |
| Chest-relative arm decomposition | Requires cross-trunk data; Jetson-only |
| Joint angle extraction | Requires kinematic model; Jetson-only |
| Robot joint commands | Robot-side; Jetson and CAN layer |
| Motion limits / speed limits | Robot-side policy |
| Cross-node data aggregation | No cross-node channel exists on the node |
| Session calibration transform storage | Jetson RAM; not node NVS |
| Safe-home trajectory generation | Jetson + CAN actuator layer |

PROC-REQ-017: Node firmware shall contain no code path that accesses data from any other node, computes any robot-joint quantity, or applies any session calibration transform.

---

## 9. Why Raw IMU Data Is Not the Correct Contract

Transmitting raw accel + gyro + mag instead of a fused quaternion is the wrong architecture for this system. The arguments are decisive:

**dt accuracy.** The Madgwick filter's gyro integration error depends on accurate dt. dt is correctly measured as the interval between SPI reads on the node — the local hardware timer has 1 µs resolution and captures the actual sample interval. If the Jetson ran the filter, it would have to reconstruct dt from transmitted timestamps plus network latency, introducing error proportional to polling jitter (typically 1–5 ms).

**Calibration locality.** Gyro bias, accel scale, and mag ellipsoid corrections are stored in the node's NVS. They were measured with that specific ICM-20948 chip. If the Jetson ran the filter, it would need access to per-node calibration tables. These would have to be transmitted or stored separately — adding complexity with no benefit.

**Fault independence.** If the Jetson's fusion thread crashes or stalls for any node, it loses orientation for that node. With local fusion, each node's filter is independent. A Jetson processing hitch affects only the downstream consumer, not the filter state.

**Bandwidth.** 9 calibrated raw floats = 36 bytes. The fused quaternion + gyro = 28 bytes (inside the 48-byte packet). Raw transmission costs more bandwidth for a less useful result.

PROC-REQ-018: The node shall always transmit fused quaternion + gyro as its primary output. Raw sensor data is available only in diagnostic mode (CMD=0x02) and is not part of the normal sensing contract.

---

## 10. Why Node Timing Discipline Matters More in a Split-Trunk System

In a single-trunk system, all packets arrive on the same serial line and are naturally ordered. In a dual-trunk system, Trunk A and Trunk B packets arrive on separate hardware interfaces and may reflect measurements taken at different moments in time.

The Jetson's body-frame construction requires that the chest quaternion (Trunk B) and each arm node's quaternion (Trunk A or B) represent approximately the same instant. The cross-trunk skew target of ≤ 8 ms means the two trunks' most recent packets must have been generated within 8 ms of each other.

This is only achievable if:
1. Each node's fusion loop is running at a consistent, well-controlled rate (not drifting ±30%).
2. Each node's `timestamp_us` accurately reflects when the IMU sample was taken.
3. The Jetson's polling schedule is sufficiently regular that packets from both trunks are requested at close to the same time.

A node with undisciplined timing (variable dt, irregular fusion cycles) makes the cross-trunk skew check unreliable. The Jetson cannot compensate for node-side timing sloppiness.

PROC-REQ-019: dt jitter shall not exceed ±10% of the nominal dt at steady state. Sustained jitter above this level indicates a CPU overload or RTOS scheduling problem and shall trigger `TIMING_ANOMALY`.

PROC-REQ-020: The imu_task shall maintain a monotonic `t_prev` sample timestamp and update it every cycle. Losing track of `t_prev` (e.g., due to a task restart) shall trigger a filter re-initialization, not continuation with incorrect dt.

---

## 11. Requirements Summary

| ID | Requirement | Priority |
|---|---|---|
| PROC-REQ-001 | f_fusion = f_acq; one fusion call per acquisition | REQUIRED |
| PROC-REQ-002 | Node transmits most recent quaternion on poll; no queue | REQUIRED |
| PROC-REQ-003 | Processing per cycle ≤ 800 µs | REQUIRED |
| PROC-REQ-004 | imu_task and fusion_task never preempted by comm_task | REQUIRED |
| PROC-REQ-005 | dt from hardware timer captures, not nominal rate | REQUIRED |
| PROC-REQ-006 | dt clamped to [2.5, 15 ms]; anomaly flagged | REQUIRED |
| PROC-REQ-007 | esp_timer_get_time() never reset mid-session | REQUIRED |
| PROC-REQ-008 | timestamp_us captured at SPI read, not at packet transmission | REQUIRED |
| PROC-REQ-009 | timestamp_us is 64-bit uint64 | REQUIRED |
| PROC-REQ-010 | seq increments every fusion cycle; resets on power cycle only | REQUIRED |
| PROC-REQ-011 | Jetson uses seq for packet loss detection; gap > 10 = fault | REQUIRED |
| PROC-REQ-012 | FAULT_CLASS hysteresis: 20 cycles to worsen, 50 to recover | REQUIRED |
| PROC-REQ-013 | Deterministic behavior at steady state | REQUIRED |
| PROC-REQ-014 | Quaternion buffer mutex or double-buffered | REQUIRED |
| PROC-REQ-015 | NVS read only at boot; calibration cached in RAM | REQUIRED |
| PROC-REQ-016 | NaN/Inf in quaternion → FAULT + identity q + re-init | REQUIRED |
| PROC-REQ-017 | No cross-node or robot-side computation in node firmware | REQUIRED |
| PROC-REQ-018 | Raw IMU data transmitted only in diagnostic mode (CMD=0x02) | REQUIRED |
| PROC-REQ-019 | dt jitter ≤ ±10% nominal at steady state | REQUIRED |
| PROC-REQ-020 | t_prev loss triggers filter re-initialization | REQUIRED |
