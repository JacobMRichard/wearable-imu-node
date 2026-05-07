# 10 — Validation and Acceptance Test Plan
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [Test Infrastructure Requirements](#2-test-infrastructure-requirements)
3. [Single-Node Bench Tests](#3-single-node-bench-tests)
4. [Seven-Node Deployment Tests](#4-seven-node-deployment-tests)
5. [Per-Trunk Tests](#5-per-trunk-tests)
6. [Dual-Trunk Simultaneous Tests](#6-dual-trunk-simultaneous-tests)
7. [Timing and Continuity Tests](#7-timing-and-continuity-tests)
8. [Calibration Tests](#8-calibration-tests)
9. [Degradation and Fault Tests](#9-degradation-and-fault-tests)
10. [Integration Readiness Checklist](#10-integration-readiness-checklist)
11. [Minimum Sensing-Layer Readiness Before Jetson Kinematics Work Begins](#11-minimum-sensing-layer-readiness-before-jetson-kinematics-work-begins)

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

Acceptance testing validates that this contract is correctly implemented and trustworthy.

---

## 1. Purpose and Scope

This document defines the complete test plan for validating the wearable IMU sensing subsystem before it is handed off to Jetson-side kinematic and teleop development (phase 2). Tests are organized from lowest-level (single-node bench) to highest-level (full 7-node dual-trunk integration), with explicit acceptance criteria for each test.

Tests are required before:
- Any sensing-layer firmware is considered release-candidate
- Any Jetson-side kinematics code is developed against the sensing layer output
- Any teleop session involving robot motion is attempted

All tests shall be documented with: test date, hardware serial numbers, firmware version, pass/fail result, and any deviations from expected behavior.

---

## 2. Test Infrastructure Requirements

| Tool/Resource | Required For | Notes |
|---|---|---|
| RS-485 USB adapter (FTDI-based, 1 Mbps capable) | Single-node bench tests | For monitoring bus traffic independently |
| Logic analyzer (≥ 8 channels, ≥ 4 MHz sample rate) | Bus timing tests | For verifying DE timing, byte-level framing |
| Known-orientation test fixture | Axis sanity tests | Rigid fixture that holds node at known 90° increments |
| 6-position accelerometer calibration fixture | Sensor calibration tests | Holds node within ±1° of each face orientation |
| Non-magnetic surface/table | IMU calibration tests | Steel furniture will corrupt magnetometer calibration |
| Rotation rate reference (e.g., turntable or servo fixture) | Gyro accuracy tests | Optional; quantifies gyro scale factor error |
| Jetson Orin Nano Super with dual RS-485 interfaces | Network and integration tests | Target production hardware |
| Python/C test harness on Jetson | Data logging and analysis | Logs packets, computes statistics, checks criteria |
| Full 7-node wearable system | Deployment tests | All nodes provisioned and calibrated |
| Test operator (human) | Wearable tests | For mounting, T-pose, motion tests |

---

## 3. Single-Node Bench Tests

These tests are performed on one node at a time, not mounted on a body, using a bench fixture.

---

### TEST-NODE-001: Boot and Self-Test Validation

**Objective:** Verify that the node correctly boots, validates NVS, runs ICM-20948 self-test, and reaches WAIT_FOR_SESSION_CAL state.

**Procedure:**
1. Power on the node with valid NVS (provisioned node_id, calibrated sensor_cal).
2. Monitor RS-485 bus for initial identity response.
3. Send Jetson-side identity poll; verify response.
4. Check that `STATUS_FAULT` is not set in the first packets.
5. Check that `SENSOR_CAL_VALID` = 1 in status flags.
6. Check that `FILTER_INITIALIZING` = 1 in initial packets, then clears after ≥ 2 seconds.

**Pass criteria:**
- Node responds to identity poll within 1 second of power-on.
- `SENSOR_CAL_VALID` = 1.
- `STATUS_FAULT` = 0.
- `FILTER_INITIALIZING` clears within T_settle + 2 seconds.

---

### TEST-NODE-002: NVS Corruption Recovery

**Objective:** Verify that the node handles corrupted NVS gracefully.

**Procedure:**
1. Intentionally corrupt the sensor_cal NVS entry (overwrite one byte of the CRC).
2. Power cycle the node.
3. Monitor startup behavior and status flags.

**Pass criteria:**
- Node boots and reaches WAIT_FOR_SESSION_CAL state (does not hang or crash).
- `SENSOR_CAL_VALID` = 0 in status flags.
- Node responds to RS-485 polls.
- Node does not set `QUATERNION_VALID` = 1 (sensor cal invalid → orientation untrusted).

---

### TEST-NODE-003: Quaternion Convention Verification

**Objective:** Verify that the transmitted quaternion correctly encodes known physical orientations.

**Procedure:**  
Using the known-orientation test fixture, hold the node at each of the following orientations (allow fusion to settle ≥ 3 seconds at each position):

| Position | Description | Expected q (approx) |
|---|---|---|
| Flat, level, reference | No rotation | `[1.0, 0.0, 0.0, 0.0]` |
| 90° rotation about Z (yaw CCW) | Node turned left 90° | `[0.707, 0.0, 0.0, 0.707]` |
| 90° rotation about X (pitch forward) | Node tilted forward 90° | `[0.707, 0.707, 0.0, 0.0]` |
| 90° rotation about Y (roll right) | Node rolled right 90° | `[0.707, 0.0, 0.707, 0.0]` |

For each position, compute the angular error between the received quaternion and the expected quaternion using: `angle_error = 2 × acos(|q_received · q_expected|)`.

**Pass criteria:**
- All 4 positions: `angle_error ≤ 5°`.
- Quaternion norm `|q|` within [0.999, 1.001] at all positions.
- `QUATERNION_VALID` = 1 at all positions (after settling).

---

### TEST-NODE-004: Gyroscope Bias Measurement

**Objective:** Measure and verify gyroscope bias after sensor calibration.

**Procedure:**
1. Place node on vibration-free surface.
2. Allow 5 minutes thermal stabilization.
3. Record gyro output at 200 Hz for 30 seconds.
4. Compute mean (bias estimate) and standard deviation per axis.

**Pass criteria:**
- |gyro_bias| ≤ 0.05 dps per axis after calibration correction (i.e., calibrated gyro output mean near zero).
- Gyro std_dev ≤ 0.3 dps per axis (within noise density expectation for 200 Hz bandwidth).

---

### TEST-NODE-005: Accelerometer Norm Static Test

**Objective:** Verify accelerometer output is well-calibrated at 1g reference.

**Procedure:**
1. Hold node still in 6 different orientations (each face up).
2. At each orientation, record 100 accel samples.
3. Compute norm at each orientation.

**Pass criteria:**
- `||accel_cal||` = 9.807 ± 0.1 m/s² at all 6 orientations (≈ ±1% error).

---

### TEST-NODE-006: Magnetometer Calibration Quality

**Objective:** Verify magnetometer calibration produces consistent field norm across orientations.

**Procedure:**
1. Move node through full orientation sphere (60 seconds of slow rotation).
2. Record `mag_xyz` (with MAG optional field enabled).
3. Compute `||mag_cal||` at each sample.

**Pass criteria:**
- `||mag_cal||` variation ≤ ±10% of mean across all samples.
- No hard-iron offset > 20% of local field magnitude (|hard_iron| / |local_field| ≤ 0.2).

---

### TEST-NODE-007: Fusion Mode Switching (9-Axis ↔ 6-Axis)

**Objective:** Verify that introducing and removing a magnetic disturbance smoothly transitions fusion mode without quaternion discontinuity.

**Procedure:**
1. Node at rest in 9-axis mode (mag valid).
2. Bring a small ferromagnet (bar magnet) within 5 cm of the node.
3. Observe `MAG_DISTURBANCE` flag and `FUSION_9AXIS` flag in packet stream.
4. Remove the magnet.
5. Observe recovery to 9-axis mode after N_valid cycles.

**Pass criteria:**
- `MAG_DISTURBANCE` flag sets within 2 polling cycles of magnet introduction.
- `FUSION_9AXIS` flag clears within 2 polling cycles of disturbance.
- Quaternion angular change during mode switch ≤ 2° (no discontinuity).
- Recovery to 9-axis after magnet removal: within N_valid / f_mag = 200 ms (at 50 Hz mag, N_valid = 10).

---

### TEST-NODE-007b: SPI Interface Verification

**Objective:** Confirm that the SPI interface (not I²C) is active and performing correctly.

**Procedure:**
1. Using a logic analyzer, capture the CS, SCK, MOSI, and MISO lines during an acquisition cycle.
2. Verify: CS asserts and de-asserts correctly; SCK runs at ≤ 7 MHz; burst read of 14 bytes completes in ≤ 20 µs.

**Pass criteria:**
- SPI mode 0 (CPOL=0, CPHA=0) confirmed by logic analyzer.
- 14-byte burst completes in ≤ 20 µs at 7 MHz.
- No I²C traffic visible on SDA/SCL (should be inactive).

---

### TEST-NODE-008: RS-485 Response Timing

**Objective:** Verify DE timing and response latency.

**Procedure:**
1. Connect a logic analyzer to: UART TX, UART RX, DE/RE pin.
2. Send a poll packet from the Jetson.
3. Capture: end of poll last stop bit → DE assert on node → first byte of node response → last stop bit of response → DE de-assert.

**Pass criteria:**
- Node DE assertion latency from poll receipt: ≤ 2 ms (FreeRTOS task scheduling + UART FIFO latency).
- DE de-assertion after last stop bit: ≤ 1 bit period (1 µs at 1 Mbps).
- Total response latency (first byte received at Jetson from poll sent): ≤ 3 ms at 1 Mbps.

---

### TEST-NODE-009: Loop Timing Discipline

**Objective:** Verify that the acquisition loop runs at the configured rate with acceptable jitter.

**Procedure:**
1. Log `timestamp_us` from 1000 consecutive packets.
2. Compute dt (timestamp delta between consecutive packets reported to Jetson).

**Pass criteria:**
- Mean dt = 1/f_poll expected (e.g., 10 ms at 100 Hz polling).
- dt std_dev ≤ 1 ms (10% of 10 ms nominal).
- No dt value > 25 ms (2.5× nominal) — indicates loop overrun or missed poll.

---

## 4. Seven-Node Deployment Tests

These tests require all 7 nodes provisioned, calibrated, and mounted on a human operator.

---

### TEST-DEPLOY-001: Full System Discovery

**Objective:** Verify all 7 nodes are discovered on the correct trunks.

**Procedure:**
1. Power on Jetson and all 7 nodes.
2. Observe discovery log.

**Pass criteria:**
- All 7 nodes discovered within 5 seconds of power-on.
- Each node reports correct `node_id`, `trunk_id`, `segment_id`, `fw_version`.
- No node appears on the wrong trunk.

---

### TEST-DEPLOY-002: T-Pose Session Calibration

**Objective:** Verify full T-pose session calibration workflow completes successfully.

**Procedure:**
1. Operator dons all 7 nodes per mounting notes.
2. Operator assumes T-pose and holds for 5+ seconds.
3. Jetson initiates T-pose capture.
4. Observe session calibration log.

**Pass criteria:**
- All 7 nodes pass acceptance criteria on first attempt.
- System transitions to SYSTEM_NOMINAL within 10 seconds of T-pose initiation.
- `SESSION_CAL_VALID` = 1 in all subsequent packets.

---

### TEST-DEPLOY-003: Bilateral Symmetry Check at T-Pose

**Objective:** Verify that left and right arm nodes produce symmetric orientations at T-pose.

**Procedure:**
1. After T-pose calibration, record 100 packets from each arm node.
2. Compute body-relative quaternion (using `T_session`) for each arm node.
3. Compare left vs. right upper arm, left vs. right forearm, left vs. right wrist orientations.

**Pass criteria:**
- At T-pose, body-relative left and right upper arm quaternions should be mirrors (180° roll apart, zero pitch/yaw). Angular error ≤ 10°.
- Same symmetric check for forearm and wrist pairs.

This test is a strong sanity check that mounting is symmetric and T-pose was performed correctly.

---

### TEST-DEPLOY-004: Torso Rotation Chest-Relative Stability Test

**Objective:** Verify that chest-relative arm orientations remain stable during torso rotation.

**Procedure:**
1. After T-pose calibration, operator holds arms still relative to torso.
2. Operator rotates torso 30° left and 30° right, 5 times.
3. Record all 7 node quaternions throughout motion.
4. Compute chest-relative arm quaternions on Jetson.

**Pass criteria:**
- Chest quaternion shows ~30° yaw during each torso rotation.
- Chest-relative arm quaternions remain within ±5° of T-pose reference throughout (arms did not move relative to torso).
- If chest-relative quaternions change significantly during pure torso rotation, there is a frame error — FAIL.

---

### TEST-DEPLOY-005: Full Range of Motion Coverage

**Objective:** Verify that all expected arm motions produce plausible quaternion outputs without saturation or fault.

**Procedure:**
1. After T-pose calibration, operator performs each of the following:
   - Shoulder abduction/adduction (arm up/down)
   - Shoulder flexion/extension (arm forward/back)
   - Elbow flexion/extension
   - Forearm supination/pronation
   - Wrist flexion/extension
   - Wrist radial/ulnar deviation
2. Record all nodes throughout each motion. Check status flags.

**Pass criteria:**
- `QUATERNION_VALID` = 1 throughout all motions (no spurious quaternion invalidity).
- `GYRO_SATURATED` = 0 for all normal-speed motions.
- `STATUS_FAULT` = 0.
- Quaternion changes smoothly; no sudden jumps > 5° between consecutive packets.

---

## 5. Per-Trunk Tests

### TEST-TRUNK-A-001: Left Trunk Only Operation

**Objective:** Verify Trunk A operates correctly with Trunk B disconnected.

**Procedure:**
1. Disconnect Trunk B from Jetson.
2. Power on Trunk A nodes and Jetson (Trunk A interface only).
3. Run discovery and data polling on Trunk A.

**Pass criteria:**
- Trunk A Bus Manager reaches TRUNK_ACTIVE within 5 seconds.
- All 3 Trunk A nodes discovered and streaming.
- System state shows TRUNK_B_DOWN (Trunk B disconnected as expected).
- Trunk A polling continues uninterrupted — Trunk B absence does not stall Trunk A.

### TEST-TRUNK-B-001: Right/Chest Trunk Only Operation

**Objective:** Verify Trunk B operates correctly with Trunk A disconnected.

**Procedure:**
1. Disconnect Trunk A from Jetson.
2. Power on Trunk B nodes and Jetson (Trunk B interface only).
3. Run discovery and data polling on Trunk B.

**Pass criteria:**
- Trunk B Bus Manager reaches TRUNK_ACTIVE within 5 seconds.
- All 4 Trunk B nodes (including NODE_CHEST) discovered and streaming.
- System state shows TRUNK_A_DOWN.
- NODE_CHEST is polled at 2× rate; chest freshness_ok = true continuously.

---

## 6. Dual-Trunk Simultaneous Tests

### TEST-DUAL-000: Cross-Trunk Skew Characterization

**Objective:** Measure actual cross-trunk skew under normal operation to validate the ≤ 8 ms target.

**Procedure:**
1. Both trunks active, all 7 nodes streaming at 100 Hz arm / 200 Hz chest.
2. Log Jetson arrival timestamps for all packets on both trunks for 60 seconds.
3. Compute `skew_ms` for every processing cycle: `|t_last_trunk_a - t_last_trunk_b|`.
4. Report: mean, std_dev, 95th percentile, 99th percentile, max skew.

**Pass criteria:**
- Mean skew ≤ 5 ms.
- 99th percentile skew ≤ 8 ms (within target).
- Max skew ≤ 15 ms (below invalid threshold).
- Zero cycles where skew > 15 ms in normal operation.

**Failure action:** If 99th percentile > 8 ms, investigate Jetson thread scheduling, UART buffer management, and inter-frame gap settings before accepting.

---

### TEST-DUAL-001: Parallel Trunk Independence Test

**Objective:** Verify that simultaneous polling on both trunks does not cause interference or performance degradation.

**Procedure:**
1. Both trunks active, all 7 nodes responding.
2. Log all packet timestamps from both trunks for 60 seconds.
3. Compute per-trunk polling rate, per-node dt statistics.

**Pass criteria:**
- Each node's effective polling rate ≥ 90 Hz (at 100 Hz target).
- No correlated timing anomalies between Trunk A and Trunk B (degradation on one trunk does not cause degradation on the other).
- CRC error rate < 0.1% on both trunks.

### TEST-DUAL-002: Chest Data Cross-Trunk Propagation Latency

**Objective:** Measure the latency between a chest packet arriving on Trunk B and being available to the Trunk A arm interpretation pipeline.

**Procedure:**
1. All 7 nodes streaming.
2. Instrument Jetson code to timestamp: (a) chest packet arrival on Trunk B, (b) shared chest record update, (c) time when Trunk A arm pipeline reads chest data.
3. Record 1000 chest packet cycles.

**Pass criteria:**
- Mean cross-trunk propagation latency ≤ 5 ms.
- 99th percentile propagation latency ≤ 20 ms.
- No chest stale-data events (chest_freshness_ok = false) during normal operation.

---

## 7. Timing and Continuity Tests

### TEST-TIME-001: Timestamp Monotonicity

**Objective:** Verify that `timestamp_us` in packets from each node is strictly monotonically increasing.

**Procedure:**
1. Log 10,000 consecutive packets from each of the 7 nodes.
2. Check each consecutive pair for `timestamp[n] < timestamp[n-1]`.

**Pass criteria:**
- Zero backwards timestamps in any node's sequence over 10,000 packets.
- Maximum timestamp delta ≤ 3 × (1/f_fusion) in µs (≤ 15 ms at 200 Hz).

### TEST-TIME-002: Sequence Number Continuity

**Objective:** Verify that sequence gaps are bounded and consistent with the fusion/polling rate ratio.

**Procedure:**
1. Log 10,000 consecutive received packets from each node.
2. Compute `seq_gap[i] = seq[i] - seq[i-1]`.
3. At 200 Hz fusion and 100 Hz polling, expected gap ≈ 2.

**Pass criteria:**
- Mean seq_gap ≈ f_fusion / f_poll (e.g., ≈ 2.0 at 200/100).
- seq_gap > 10 events: 0 in 10,000 packets under normal conditions.
- seq_gap < 1 (backward seq) events: 0 in 10,000 packets.

### TEST-TIME-003: dt Jitter Characterization

**Objective:** Measure actual dt distribution in the node firmware.

**Procedure:**
1. Log 1,000 packets from one node.
2. The `health.timing_anomaly_count` field provides a window-based metric.
3. For precise measurement: enable MAG optional field and record consecutive `timestamp_us` deltas as observed from the Jetson (using received timestamps, accounting for polling rate).

**Pass criteria:**
- dt std_dev ≤ 10% of nominal dt (0.5 ms at 5 ms nominal for 200 Hz).
- `health.timing_anomaly_count` ≤ 2 out of 100 in steady state.

---

## 8. Calibration Tests

### TEST-CAL-001: Sensor Calibration Repeatability

**Procedure:** (See `04_calibration_and_session_setup.md`, Section 9.1)

**Pass criteria:**
- Max gyro bias variation across 3 runs ≤ 0.05 dps per axis.

### TEST-CAL-002: NVS Calibration Persistence Across Power Cycle

**Procedure:** (See `04_calibration_and_session_setup.md`, Section 9.2)

**Pass criteria:**
- Calibration values bitwise identical after power cycle.
- CRC validation passes.

### TEST-CAL-003: T-Pose Repeatability Across 5 Remounts

**Procedure:** (See `04_calibration_and_session_setup.md`, Section 9.3)

**Pass criteria:**
- `T_session` angular deviation across 5 remounts ≤ 5°.

### TEST-CAL-004: T-Pose Acceptance Rejection on Poor Execution

**Procedure:** (See `04_calibration_and_session_setup.md`, Section 9.4)

**Pass criteria:**
- System rejects T-pose when operator moves during capture.
- System rejects T-pose when acceptance criteria are not met.
- Informative failure report produced.

---

## 9. Degradation and Fault Tests

### TEST-FAULT-001: Node Dropout Mid-Session

**Objective:** Verify system behavior when one node loses power mid-session.

**Procedure:**
1. All 7 nodes streaming; SYSTEM_NOMINAL.
2. Disconnect power from NODE_L_FORE.
3. Observe system state transitions and time to declare node absent.
4. Reconnect NODE_L_FORE.
5. Observe recovery sequence.

**Pass criteria:**
- NODE_L_FORE declared absent within `RETRY_THRESHOLD × (1/f_poll)` seconds (≤ 30 ms at 100 Hz, 3 retries).
- System transitions to SYSTEM_DEGRADED within 100 ms of node loss.
- Trunk A continues polling NODE_L_UPPER and NODE_L_WRIST normally.
- NODE_L_FORE recovery: within 5 seconds of reconnect, node appears in WAIT_FOR_SESSION_CAL.
- After T-pose re-run, System returns to SYSTEM_NOMINAL.

### TEST-FAULT-002: Trunk A Full Failure and Recovery

**Procedure:** (See Example Sequence 5.4)

**Pass criteria:**
- TRUNK_A_DOWN within 500 ms of all-node failure.
- Trunk B unaffected (right arm + chest continue streaming without interruption).
- Recovery after cable repair: full T-pose required; system returns to NOMINAL.

### TEST-FAULT-003: Trunk B Full Failure (Including Chest)

**Pass criteria:**
- TRUNK_B_DOWN within 500 ms.
- ALL teleop immediately halted (not just right arm).
- Trunk A Bus Manager continues polling Trunk A nodes (their data is valid but unusable).
- After recovery, full T-pose required.

### TEST-FAULT-004: Chest Node Fault With Trunk B Arm Nodes Alive

**Procedure:** (See Example Sequence 5.6)

**Pass criteria:**
- CHEST_UNAVAILABLE declared within CHEST_FRESHNESS_LIMIT_MS (100 ms) of last valid chest packet.
- System halts all teleop within 100 ms of CHEST_UNAVAILABLE declaration.
- Jetson issues safe-home command sequence over CAN (or logs the intent if CAN is not connected in this test setup).
- Right arm nodes continue responding to polls (verifiable from log).
- After NODE_CHEST recovery and full T-pose, system returns to NOMINAL.
- Cross-trunk skew during chest dropout: log whether skew exceeded 15 ms threshold during the event.

### TEST-FAULT-005: Magnetic Disturbance on One Node

**Objective:** Verify that a magnetic disturbance on one arm node does not affect other nodes.

**Procedure:**
1. All 7 nodes streaming in 9-axis mode.
2. Bring a ferromagnet within 3 cm of NODE_R_WRIST only.
3. Observe NODE_R_WRIST status flags and fusion mode.
4. Verify all other nodes remain in 9-axis mode.

**Pass criteria:**
- NODE_R_WRIST: `MAG_DISTURBANCE` = 1, `FUSION_9AXIS` = 0 (falls to 6-axis).
- All 6 other nodes: `MAG_DISTURBANCE` = 0, `FUSION_9AXIS` = 1 (unaffected).
- No quaternion discontinuity on any node during the disturbance event.

### TEST-FAULT-006: DE Pin Stuck High (Bus Contention Simulation)

**Objective:** Verify that a node with stuck-high DE does not permanently disable the trunk.

**Procedure:**
1. Simulate stuck-high DE on NODE_L_UPPER by holding DE pin high after response.
2. Observe effect on Trunk A bus traffic.
3. Disconnect NODE_L_UPPER.
4. Verify NODE_L_FORE and NODE_L_WRIST resume communication.

**Pass criteria:**
- Trunk A corrupts during DE contention (expected — bus is fighting).
- Other Trunk A nodes may time out during contention.
- After NODE_L_UPPER disconnected: Trunk A recovers; NODE_L_FORE and NODE_L_WRIST respond normally.
- Trunk B completely unaffected throughout.

---

## 10. Integration Readiness Checklist

The following checklist must be fully completed and signed off before any Jetson-side kinematics or teleop code development begins against the sensing layer.

### Firmware and Hardware

- [ ] All 7 nodes provisioned with correct IDs, trunk assignments, and segment assignments
- [ ] All 7 nodes have valid sensor calibration in NVS (CRC passing, timestamp recent)
- [ ] All 7 nodes running the same firmware version
- [ ] Both trunks terminated with correct 120 Ω + failsafe resistors
- [ ] Both trunks verified at target baud rate (1 Mbps)

### Single-Node Tests

- [ ] TEST-NODE-001 passed (all 7 nodes individually)
- [ ] TEST-NODE-002 passed
- [ ] TEST-NODE-003 passed (quaternion convention verified) — **Critical**
- [ ] TEST-NODE-004 passed (gyro bias < 0.05 dps per axis, all 7 nodes)
- [ ] TEST-NODE-005 passed (accel norm ± 1%, all 7 nodes)
- [ ] TEST-NODE-006 passed (mag cal quality, all 7 nodes)
- [ ] TEST-NODE-007 passed (fusion mode switching)
- [ ] TEST-NODE-008 passed (DE timing, all 7 nodes)
- [ ] TEST-NODE-009 passed (loop timing jitter)

### Network and Trunk Tests

- [ ] TEST-TRUNK-A-001 passed
- [ ] TEST-TRUNK-B-001 passed
- [ ] TEST-DUAL-001 passed (parallel trunk independence)
- [ ] TEST-DUAL-002 passed (chest cross-trunk latency ≤ 5 ms mean)

### Timing and Continuity Tests

- [ ] TEST-TIME-001 passed (timestamp monotonicity, all nodes)
- [ ] TEST-TIME-002 passed (sequence continuity)
- [ ] TEST-TIME-003 passed (dt jitter)

### Calibration Tests

- [ ] TEST-CAL-001 passed (sensor cal repeatability)
- [ ] TEST-CAL-002 passed (NVS persistence)
- [ ] TEST-CAL-003 passed (T-pose remount repeatability ≤ 5°)
- [ ] TEST-CAL-004 passed (T-pose rejection on poor execution)

### Deployment Tests (Full System)

- [ ] TEST-DEPLOY-001 passed (7-node discovery)
- [ ] TEST-DEPLOY-002 passed (T-pose session calibration)
- [ ] TEST-DEPLOY-003 passed (bilateral symmetry at T-pose)
- [ ] TEST-DEPLOY-004 passed (chest-relative stability during torso rotation) — **Critical**
- [ ] TEST-DEPLOY-005 passed (full ROM without faults)

### Fault and Degradation Tests

- [ ] TEST-FAULT-001 passed (node dropout + recovery)
- [ ] TEST-FAULT-002 passed (Trunk A full failure)
- [ ] TEST-FAULT-003 passed (Trunk B full failure)
- [ ] TEST-FAULT-004 passed (chest fault with arm nodes alive) — **Critical**
- [ ] TEST-FAULT-005 passed (magnetic disturbance isolation)
- [ ] TEST-FAULT-006 passed (bus contention)

---

## 11. Minimum Sensing-Layer Readiness Before Jetson Kinematics Work Begins

Even before the full checklist above is completed, the following minimum subset must pass before any phase-2 kinematics development can start against the live sensing layer:

### Hard Gates (Must Pass Before Any Phase-2 Code Development)

| Test | Why It Is a Hard Gate |
|---|---|
| **TEST-NODE-003: Quaternion convention verified** | If the quaternion convention is wrong, all kinematic code built on it will be wrong. This is a silent error that cannot be discovered by inspecting code — it requires physical measurement. |
| **TEST-NODE-007b: SPI interface verified** | Confirms the fixed architectural decision (SPI only) is correctly implemented before any production firmware is accepted. |
| **TEST-DEPLOY-004: Chest-relative stability during torso rotation** | Validates the fundamental body-reference architecture. If chest-relative decomposition is wrong, all arm kinematics are wrong. |
| **TEST-CAL-003: T-pose remount repeatability ≤ 5°** | If session calibration is unrepeatable, kinematic code cannot be reliably tested across sessions. |
| **TEST-DUAL-000: Cross-trunk skew ≤ 8 ms 99th percentile** | Validates that the fixed skew thresholds (8 ms / 15 ms) are achievable on real hardware. If not, the thresholds or polling schedule must be revised before phase-2. |
| **TEST-FAULT-004: Chest fault → all teleop halted + safe-home intent logged** | Safety gate. Must confirm chest failure correctly stops all output and triggers safe-home before any robot motion is attempted. |

### Minimum Data Contract Validation

Before writing any phase-2 kinematic code, a Jetson-side test consumer shall:
1. Log ≥ 10 minutes of normal operation with an operator wearing all 7 nodes.
2. Verify that all packets have `QUATERNION_VALID = 1` > 99% of the time.
3. Verify that `SESSION_CAL_VALID = 1` throughout.
4. Verify that chest-relative arm quaternions are stable (< 2° std dev) when the operator holds still.
5. Verify that the packet format parser produces no CRC errors, no version errors, and no offset errors on the logged data.

Only after these minimum validations should phase-2 kinematic development begin against the sensing layer output.
