# 07 — Dual RS-485 Network Architecture and Bus Contract
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

The RS-485 network is the transport layer for this contract. Its architecture is fixed; the decisions below are not open for reconsideration in phase 1.

---

## Table of Contents

1. [Topology](#1-topology)
2. [Trunk Membership](#2-trunk-membership)
3. [Jetson as Master of Both Trunks](#3-jetson-as-master-of-both-trunks)
4. [Half-Duplex Communication Discipline](#4-half-duplex-communication-discipline)
5. [Master-Polled Request/Response Protocol](#5-master-polled-requestresponse-protocol)
6. [Node Addressing](#6-node-addressing)
7. [Polling Schedule](#7-polling-schedule)
8. [Timeout and Retry Behavior](#8-timeout-and-retry-behavior)
9. [Cross-Trunk Skew Policy](#9-cross-trunk-skew-policy)
10. [Chest-Node Freshness Policy](#10-chest-node-freshness-policy)
11. [Node Dropout and Recovery](#11-node-dropout-and-recovery)
12. [Trunk Dropout Behavior](#12-trunk-dropout-behavior)
13. [Asymmetric Degradation Table](#13-asymmetric-degradation-table)
14. [Why Asynchronous Transmission Is Prohibited](#14-why-asynchronous-transmission-is-prohibited)
15. [Why Split Trunks Improve Isolation and Complicate Fusion](#15-why-split-trunks-improve-isolation-and-complicate-fusion)
16. [Why Chest on Trunk B Still Serves the Entire System](#16-why-chest-on-trunk-b-still-serves-the-entire-system)
17. [Network Requirements Summary](#17-network-requirements-summary)

---

## 1. Topology

```
JETSON ORIN NANO SUPER
│
├── UART_A ──────────────────────────────────── TRUNK A  (Left Arm)
│   120Ω at Jetson end                          3 nodes
│   120Ω at NODE_L_WRIST end
│   Failsafe bias (560Ω pull-up A, 560Ω pull-down B) at Jetson end
│
│   NODE_L_UPPER [0x01] ── NODE_L_FORE [0x02] ── NODE_L_WRIST [0x03]
│
└── UART_B ──────────────────────────────────── TRUNK B  (Right + Chest)
    120Ω at Jetson end                          4 nodes
    120Ω at NODE_R_WRIST end
    Failsafe bias at Jetson end

    NODE_CHEST [0x00] ── NODE_R_UPPER [0x04] ── NODE_R_FORE [0x05] ── NODE_R_WRIST [0x06]
```

Both trunks are linear (daisy-chain). No star topologies, no stubs.

NET-REQ-001: Each trunk shall be terminated with 120 Ω at both physical endpoints. Failsafe bias resistors (560 Ω to +3.3 V on A line; 560 Ω to GND on B line) shall be installed at the Jetson end of each trunk to define the idle bus state when no driver is active.

NET-REQ-002: Baud rate is **1 Mbps** on both trunks. 115200 bps is permitted only for initial bench bring-up and shall not be used in any session involving teleoperation.

---

## 2. Trunk Membership

| Node ID | Name | Segment | Trunk |
|---|---|---|---|
| 0x00 | NODE_CHEST | Chest / body reference | **Trunk B** |
| 0x01 | NODE_L_UPPER | Left upper arm | Trunk A |
| 0x02 | NODE_L_FORE | Left forearm | Trunk A |
| 0x03 | NODE_L_WRIST | Left wrist | Trunk A |
| 0x04 | NODE_R_UPPER | Right upper arm | Trunk B |
| 0x05 | NODE_R_FORE | Right forearm | Trunk B |
| 0x06 | NODE_R_WRIST | Right wrist | Trunk B |

Trunk membership is determined by physical cable routing. Node IDs are globally unique across both trunks.

---

## 3. Jetson as Master of Both Trunks

NET-REQ-003: The Jetson is the sole bus master for Trunk A and Trunk B. No node transmits without first receiving a poll from the Jetson.

NET-REQ-004: The Jetson shall maintain two independent bus-manager contexts:
- **Bus Manager A** (Trunk A): polls NODE_L_UPPER, NODE_L_FORE, NODE_L_WRIST
- **Bus Manager B** (Trunk B): polls NODE_CHEST, NODE_R_UPPER, NODE_R_FORE, NODE_R_WRIST

NET-REQ-005: Bus Manager A and Bus Manager B operate independently in separate threads. A stall or fault in one trunk's manager shall not block the other trunk's polling loop.

---

## 4. Half-Duplex Communication Discipline

At any instant, exactly one device drives the RS-485 bus. All others are in receive mode. The following sequence governs every transaction:

1. All nodes: DE=0 (receive mode, idle)
2. Jetson Bus Manager: asserts its transceiver DE=1, transmits 6-byte poll packet, de-asserts DE=0
3. Inter-frame gap: minimum 2 ms (configurable). Allows bus to settle and node UART FIFO to be read.
4. Addressed node: asserts DE=1, transmits 48-byte production packet, awaits TXFIFO_EMPTY interrupt, de-asserts DE=0
5. Jetson: receives 48-byte response; CRC check; update node data table

NET-REQ-006: The inter-frame gap (step 3) shall be ≥ 2 ms at 1 Mbps. Reducing below 2 ms risks the node not having completed address filtering and DE assertion before the Jetson's receiver window opens.

NET-REQ-007: Each node shall de-assert DE within one bit period (1 µs at 1 Mbps) after the last stop bit of its response. DE de-assertion shall be triggered by the TXFIFO_EMPTY interrupt, not by a software delay.

NET-REQ-008: Nodes shall default to DE=0 after any reset. The THVD1450D DE pin shall be driven by a GPIO that defaults low on MCU reset. A node that resets with DE=1 will corrupt the bus until its reset completes — this must not happen.

---

## 5. Master-Polled Request/Response Protocol

**Poll packet (Jetson → Node): 6 bytes**

| Offset | Size | Field | Value |
|---|---|---|---|
| 0 | 1 | start | 0xAA |
| 1 | 1 | trunk_id | 0x00 or 0x01 |
| 2 | 1 | node_id | 0x00–0x06 |
| 3 | 1 | cmd | 0x01 = production poll; 0x02 = diagnostic poll |
| 4–5 | 2 | crc16 | CRC-16/MODBUS over bytes 0–3 |

**Response packet (Node → Jetson):**
- CMD=0x01: 48-byte production packet (see `08_packet_protocol_and_data_contract.md`)
- CMD=0x02: 80-byte diagnostic packet

NET-REQ-009: A node that receives a poll with its node_id but a CRC error shall not respond (no DE assertion). A corrupted poll is not a valid poll.

NET-REQ-010: A node that receives a poll with a node_id other than its own shall not respond. Address filtering is mandatory.

NET-REQ-011: CMD=0x02 (diagnostic) polls shall not be issued during active teleoperation. The additional 32 bytes of diagnostic response consumes an extra ~256 µs at 1 Mbps, which disrupts the polling schedule.

---

## 6. Node Addressing

Node IDs are **globally unique** across both trunks: 0x00–0x06. No two nodes share an ID regardless of trunk.

**Rationale:** With 7 nodes, a global ID space is trivially manageable. Trunk-local reuse risks bus contention if a node is provisioned with a wrong trunk assignment — global IDs make such errors detectable immediately (wrong node responds to a different trunk's polls).

NET-REQ-012: Each node shall store its globally unique node_id in NVS. Nodes with unconfigured or invalid node_ids (CRC fail on node_config) shall not respond to any poll and shall indicate the misconfiguration via status LED.

---

## 7. Polling Schedule

### 7.1 Rate

**Phase-1 polling rate: 100 Hz per node** on both trunks. This is the baseline. 200 Hz polling is a future option if wrist-heavy task latency proves insufficient; it is not required for phase 1.

### 7.2 Round-Robin Schedule

Each Bus Manager polls its nodes in a fixed round-robin at 100 Hz per node. NODE_CHEST is polled at **2× the arm node rate** (200 Hz effective) to minimize chest freshness lag and cross-trunk skew.

**Trunk B polling pattern (NODE_CHEST at 2×):**
```
Cycle 1: Poll NODE_CHEST    → response
Cycle 2: Poll NODE_R_UPPER  → response
Cycle 3: Poll NODE_CHEST    → response
Cycle 4: Poll NODE_R_FORE   → response
Cycle 5: Poll NODE_CHEST    → response
Cycle 6: Poll NODE_R_WRIST  → response
[repeat at 600 transactions/second = 167 Hz loop for full Trunk B pattern]
```

Effective rates: NODE_CHEST ≈ 200 Hz; right arm nodes ≈ 100 Hz each.

### 7.3 Transaction Time Budget Verification (at 1 Mbps)

```
Per transaction (poll + gap + response):
  poll TX:   6 bytes × 10 bits / 1 Mbps = 60 µs
  gap:       2 ms
  response:  48 bytes × 10 bits / 1 Mbps = 480 µs
  ─────────────────────────────────────────────────
  total:     ~2.54 ms per transaction

Trunk A (3 nodes at 100 Hz each):
  300 transactions/s × 2.54 ms = 762 ms/s bus occupancy = 76.2%  ← within budget

Trunk B (NODE_CHEST at 200 Hz + 3 arm nodes at 100 Hz):
  500 transactions/s × 2.54 ms = 1270 ms/s = 127%  ← OVERFLOW at 2 ms gap
```

**Correction for Trunk B:** With NODE_CHEST at 200 Hz and 3 arm nodes at 100 Hz, Trunk B requires reducing the inter-frame gap or accepting a slightly lower effective rate.

At 1 ms inter-frame gap:
```
  Per transaction: 60 + 1000 + 480 = 1540 µs
  Trunk B load: 500 × 1.54 ms = 770 ms/s = 77%  ← acceptable
```

NET-REQ-013: The inter-frame gap shall be **1 ms** for Trunk B to accommodate the NODE_CHEST 2× polling rate within the 1 Mbps bandwidth budget. Trunk A may use a 2 ms gap. Both values are configurable in the Jetson bus manager.

### 7.4 Latency Implications

With 100 Hz arm node polling and 200 Hz chest polling at 1 ms inter-frame gap:
- Arm node data age at Jetson: ≤ 10 ms (100 Hz) + ~5 ms processing overhead = **≤ 15 ms typical**
- Chest data age at Jetson: ≤ 5 ms (200 Hz) + overhead = **≤ 10 ms typical**
- End-to-end latency (motion → IMU sample → fusion → RS-485 → Jetson): **≤ 50 ms typical, ≤ 80 ms worst-case**

This meets the system timing targets.

---

## 8. Timeout and Retry Behavior

### 8.1 Response Timeout

**`T_response_timeout` = 5 ms.** Fixed for phase 1. This covers worst-case node FreeRTOS scheduling latency (≤ 1 ms) + UART transmission at 1 Mbps (≤ 0.5 ms) + margin (3.5 ms).

NET-REQ-014: If no valid response arrives within 5 ms of a poll, the transaction is a failure. The bus manager proceeds to the next scheduled node. The failed node is retried in the next round-robin cycle.

### 8.2 Retry Policy

NET-REQ-015: After **3 consecutive poll failures** on a node, the bus manager declares that node ABSENT/TIMEOUT. The node's data is marked stale. The polling schedule continues attempting that node at a reduced rate (every 5th cycle, i.e., every 50 ms) to detect recovery.

NET-REQ-016: A CRC error in a received response counts as a poll failure. Corrupted data is not passed to the orientation consumer.

NET-REQ-017: On node recovery (response received after timeout), the bus manager clears the consecutive-failure counter and resumes normal polling rate. However, the node's session calibration status is re-read from the first response. If `SESSION_CAL_VALID = 0` (node rebooted during outage), the system transitions to SESSION_NOT_CALIBRATED.

---

## 9. Cross-Trunk Skew Policy

Cross-trunk skew is the temporal offset between the most recently received valid packet from Trunk A and the most recently received valid packet from Trunk B. This skew directly affects the quality of the unified body frame.

**Policy (fixed for phase 1):**

| Skew | Designation | Action |
|---|---|---|
| ≤ 8 ms | Target | Body frame is valid; normal operation |
| 8–15 ms | Warning | Body frame is used; Jetson logs SKEW_WARNING |
| > 15 ms | Invalid | Body frame is discarded for this cycle; Jetson logs SKEW_INVALID |

NET-REQ-018: Cross-trunk skew shall be computed every Jetson processing cycle as:
```
skew_ms = |t_last_valid_trunk_a_arrival_ms - t_last_valid_trunk_b_arrival_ms|
```
where `t_last_valid_trunk_a_arrival_ms` and `t_last_valid_trunk_b_arrival_ms` are Jetson wall-clock times of the last CRC-passing packets from each trunk.

NET-REQ-019: When `skew_ms > 15 ms`, the Jetson shall not produce a body frame for that cycle. It shall log the event and attempt recovery on the next cycle. If skew_ms > 15 ms persists for > 500 ms, the system transitions to SYSTEM_DEGRADED.

NET-REQ-020: Cross-trunk skew is measured from Jetson arrival timestamps, not from node-local `timestamp_us` values. Node timestamps are used for within-node continuity checks only (sequence gaps, dt anomalies).

**Why these thresholds:** At 100 Hz arm polling and 200 Hz chest polling, the natural arrival offset between Trunk A and Trunk B packets is typically 2–5 ms (driven by polling schedule offset and processing time). An 8 ms target leaves 3–6 ms margin for scheduling jitter. At > 15 ms, the temporal mismatch between chest orientation (Trunk B) and arm orientation (Trunk A) introduces body-relative orientation error exceeding ~1.5° even for moderate torso rotation rates — this is unacceptable for precise arm kinematics.

---

## 10. Chest-Node Freshness Policy

The chest node provides the body reference frame. Its freshness is managed separately from general node freshness.

**`CHEST_FRESHNESS_LIMIT_MS` = 100 ms.** Fixed for phase 1.

```
chest_stale = (jetson_now_ms - ChestRecord.jetson_arrival_ms) > 100
```

If `chest_stale`:
- Declare `CHEST_UNAVAILABLE`
- Immediately halt all teleop output
- Initiate safe-home return over CAN
- Continue polling NODE_CHEST for recovery

NET-REQ-021: **Hold-last-valid chest is not the normal operating mode.** The Jetson does not substitute a stale chest orientation to extend operation during chest dropouts. A chest older than 100 ms is invalid for teleoperation purposes.

An optional bounded tolerance of ≤ 50 ms may be implemented to absorb single dropped chest packets (polling artifacts). This tolerance window is counted from the last valid chest packet. It is a dropped-packet buffer, not a fallback strategy for sustained chest loss.

NET-REQ-022: If NODE_CHEST recovers after a CHEST_UNAVAILABLE event (begins responding with valid packets), the system shall require a full T-pose session recalibration before teleoperation resumes. A re-connected chest node cannot be assumed to represent the same body orientation it had before the dropout.

NET-REQ-023: Chest data freshness is monitored by both the Trunk B bus manager (which updates `ChestRecord.jetson_arrival_ms`) and both arm interpretation pipelines (which read `ChestRecord.valid`). All three contexts must independently check chest validity.

---

## 11. Node Dropout and Recovery

A node dropout is when one node on a trunk stops responding while other nodes on the same trunk continue.

**Trunk A (left arm) node dropout:**
- Bus Manager A declares the node ABSENT after 3 consecutive failures.
- Polling continues on the other Trunk A nodes without interruption.
- The dropped node's slot is attempted at reduced rate (every 5th cycle).
- System state → SYSTEM_DEGRADED (arm node lost).

**Trunk B (right arm) node dropout (non-chest):**
- Same as Trunk A procedure above.
- Chest node continues polling at 2× rate; chest freshness unaffected.

**NODE_CHEST dropout:**
- Bus Manager B detects chest failures.
- After 3 consecutive chest failures (≈ 15 ms at 200 Hz chest polling): `chest_stale` becomes true.
- After 100 ms: CHEST_UNAVAILABLE declared regardless of individual poll retry count.
- System halts teleop and executes safe-home.
- See Section 10 for full chest freshness policy.

**Node DE stuck high (bus contention):**
A node that resets with DE=1 high will corrupt Trunk traffic until reset completes. Other nodes on the same trunk will experience systematic poll failures. This is identifiable because all nodes on one trunk fail simultaneously rather than one node in isolation.

NET-REQ-024: When all nodes on a trunk fail simultaneously (as opposed to a single node failing), the bus manager shall flag BUS_CONTENTION as a probable cause and log it separately from individual node dropout events.

---

## 12. Trunk Dropout Behavior

**Trunk A fully down** (all 3 left arm nodes non-responsive for > `TRUNK_TIMEOUT_MS`):
- System → TRUNK_A_DOWN
- Left arm teleop halted; right arm and chest continue normally on Trunk B
- Bus Manager A continues sending probe polls at low rate for recovery detection

**Trunk B fully down** (all 4 right+chest nodes non-responsive for > `TRUNK_TIMEOUT_MS`):
- System → TRUNK_B_DOWN
- **All** teleop halted (chest lost; no body reference)
- Bus Manager B continues sending probe polls
- Trunk A data is valid but unusable without chest reference

**`TRUNK_TIMEOUT_MS` = 500 ms.** Fixed for phase 1.

NET-REQ-025: TRUNK_B_DOWN triggers the same safe-home response as CHEST_UNAVAILABLE. The distinction matters for diagnostics but not for the robot safety response.

NET-REQ-026: Each trunk's bus manager shall declare TRUNK_DOWN independently. Trunk A down does not affect Trunk B management, and vice versa.

---

## 13. Asymmetric Degradation Table

| NODE_CHEST | Trunk A Arm Nodes | Trunk B Arm Nodes | System State | Teleop |
|---|---|---|---|---|
| NOMINAL | All NOMINAL | All NOMINAL | SYSTEM_NOMINAL | Yes |
| NOMINAL | Any WARNING | Any WARNING | SYSTEM_WARNING | Yes |
| NOMINAL | Any DEGRADED/FAULT | Any state | SYSTEM_DEGRADED | No; safe-home |
| WARNING | Any state | Any state | SYSTEM_WARNING minimum | Yes |
| DEGRADED | Any | Any | CHEST_UNAVAILABLE | No; safe-home |
| FAULT | Any | Any | CHEST_UNAVAILABLE | No; safe-home |
| Timeout > 100 ms | Any | Any | CHEST_UNAVAILABLE | No; safe-home |
| Trunk B DOWN | N/A (all lost) | TRUNK_B_DOWN | No; safe-home |
| Any state | Trunk A DOWN | Any | TRUNK_A_DOWN | Left arm halted only |

---

## 14. Why Asynchronous Transmission Is Prohibited

Uncontrolled asynchronous node transmission is prohibited for three concrete reasons:

1. **Silent collisions.** RS-485 has no collision detection. Two nodes transmitting simultaneously produces corrupted data on both sides. The Jetson receives garbage with no indication of the collision. The only prevention is protocol discipline.

2. **No absence detection.** In a polled system, a node that fails to respond is immediately detectable (timeout). In an async system, silence is ambiguous — the node could be healthy but idle, or dead.

3. **No flow control.** If the Jetson falls behind processing, async-transmitting nodes continue flooding the bus. There is no backpressure mechanism without polling.

NET-REQ-027: All node transmissions shall be in response to a valid, CRC-passing, address-matched poll packet from the Jetson. Spontaneous node transmission is a firmware defect.

---

## 15. Why Split Trunks Improve Isolation and Complicate Fusion

**Isolation improvement:** A hardware fault on Trunk A (broken cable, short circuit, node with stuck DE) is contained to the left arm. Trunk B continues operating normally. In a single-trunk design, the same fault silences all 7 nodes.

**Complication introduced:** The Jetson must unify data from two buses that have no common clock, no natural synchronization point, and may differ in timing by up to the cross-trunk skew budget. The cross-trunk skew policy (Section 9) is the concrete mechanism for managing this complication.

The split-trunk design is the correct choice. The complication is manageable; the fault isolation benefit is not achievable any other way at this cable topology.

---

## 16. Why Chest on Trunk B Still Serves the Entire System

NODE_CHEST lives on Trunk B but is logically required by both the right arm pipeline (same trunk) and the left arm pipeline (Trunk A). The Jetson is the integration point:

```
Trunk B Bus Manager → receives NODE_CHEST packet
                    → writes ChestRecord (shared memory)

Trunk B right arm consumer ← reads ChestRecord
Trunk A left arm consumer  ← reads ChestRecord
```

The shared ChestRecord (see `08_packet_protocol_and_data_contract.md`, Section 12) is the mechanism that makes this work. Both consumers check `ChestRecord.valid` before use. The chest node's trunk membership affects its physical cable routing, not its logical role.

---

## 17. Network Requirements Summary

| ID | Requirement | Priority |
|---|---|---|
| NET-REQ-001 | 120 Ω termination at both trunk endpoints; failsafe bias at Jetson | REQUIRED |
| NET-REQ-002 | Baud rate 1 Mbps; 115200 for bench bring-up only | REQUIRED |
| NET-REQ-003 | Jetson is sole bus master; no node transmits without poll | REQUIRED |
| NET-REQ-004 | Two independent bus-manager contexts (A and B) | REQUIRED |
| NET-REQ-005 | Bus Manager A and B operate in separate threads | REQUIRED |
| NET-REQ-006 | Inter-frame gap ≥ 1 ms (Trunk B), ≥ 2 ms (Trunk A) | REQUIRED |
| NET-REQ-007 | Node DE de-asserted via TXFIFO_EMPTY interrupt | REQUIRED |
| NET-REQ-008 | Node DE defaults low (receive) after MCU reset | REQUIRED |
| NET-REQ-009 | Node ignores polls with CRC errors (no response, no DE) | REQUIRED |
| NET-REQ-010 | Node ignores polls addressed to other node_ids | REQUIRED |
| NET-REQ-011 | CMD=0x02 not issued during active teleoperation | REQUIRED |
| NET-REQ-012 | Node IDs globally unique; unconfigured nodes do not respond | REQUIRED |
| NET-REQ-013 | 1 ms inter-frame gap on Trunk B to support NODE_CHEST at 2× rate | REQUIRED |
| NET-REQ-014 | Response timeout = 5 ms; proceed to next node on timeout | REQUIRED |
| NET-REQ-015 | 3 consecutive failures → node ABSENT; retry at reduced rate | REQUIRED |
| NET-REQ-016 | CRC error in response = poll failure | REQUIRED |
| NET-REQ-017 | Recovered node: re-read SESSION_CAL_VALID; recal if needed | REQUIRED |
| NET-REQ-018 | Cross-trunk skew computed every cycle from Jetson arrival timestamps | REQUIRED |
| NET-REQ-019 | Skew > 15 ms → body frame invalid; log; SYSTEM_DEGRADED if sustained | REQUIRED |
| NET-REQ-020 | Cross-trunk skew measured from Jetson arrival timestamps only | REQUIRED |
| NET-REQ-021 | Chest freshness limit = 100 ms; hold-last-valid is not normal mode | REQUIRED |
| NET-REQ-022 | Chest recovery requires full T-pose recalibration | REQUIRED |
| NET-REQ-023 | Chest freshness checked by Bus Manager B and both arm consumers | REQUIRED |
| NET-REQ-024 | All-trunk simultaneous failures flagged as BUS_CONTENTION | REQUIRED |
| NET-REQ-025 | TRUNK_B_DOWN → same safe-home response as CHEST_UNAVAILABLE | REQUIRED |
| NET-REQ-026 | Each trunk's DOWN state declared independently | REQUIRED |
| NET-REQ-027 | Spontaneous node transmission is a firmware defect | REQUIRED |
