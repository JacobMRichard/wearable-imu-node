# 08 — Packet Protocol and Data Contract
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

This contract is the binding interface between the sensing layer and all downstream consumers. It does not change per-node or per-trunk. It applies to all 7 nodes.

---

## Table of Contents

1. [Packet Modes](#1-packet-modes)
2. [Production Packet — Binary Layout](#2-production-packet--binary-layout)
3. [Status Bitfield](#3-status-bitfield)
4. [Field Definitions and Units](#4-field-definitions-and-units)
5. [Encoding Rules](#5-encoding-rules)
6. [CRC Algorithm](#6-crc-algorithm)
7. [Poll Command Format](#7-poll-command-format)
8. [Diagnostic Packet — On-Demand Only](#8-diagnostic-packet--on-demand-only)
9. [Packet Parsing Rules](#9-packet-parsing-rules)
10. [Invalid and Stale Packet Handling](#10-invalid-and-stale-packet-handling)
11. [Versioning Rules](#11-versioning-rules)
12. [Chest Packet Cross-Trunk Usage](#12-chest-packet-cross-trunk-usage)
13. [Jetson-Side Freshness Policy](#13-jetson-side-freshness-policy)
14. [Requirements Summary](#14-requirements-summary)

---

## 1. Packet Modes

There are exactly two packet modes. Mixing mode concepts is not permitted.

| Mode | Trigger | Contents | Size |
|---|---|---|---|
| **Production** | Every normal poll (CMD=0x01) | Required fields only | **48 bytes** |
| **Diagnostic** | Explicit diagnostic poll (CMD=0x02) | Production fields + debug fields | ≤ 82 bytes |

**Production mode is the default and only mode used during teleoperation.** Diagnostic mode is used for bench characterization, calibration verification, and fault investigation. No diagnostic fields appear in the production packet. No production session shall rely on diagnostic fields being present.

**Why this split is correct:**
- 48-byte production packets at 100 Hz per node on a 1 Mbps bus occupy ≈ 38.4 kbps per node — well within budget with margin for polling overhead.
- Accel, mag, per-counter health data, and temperature are not needed by the Jetson's orientation-to-joint pipeline. The status bitfield encodes everything the consumer needs to know about data trust. Detailed counters belong in diagnostic sessions, not in the control loop.
- The Jetson can detect "alive but wrong" nodes via quaternion-rate vs. gyro consistency check and static gravity alignment check — both of which use already-transmitted gyro and quaternion data. Accel transmission is not required for this purpose.

---

## 2. Production Packet — Binary Layout

All byte offsets are from the first byte of the packet (start_byte at offset 0). Total: **48 bytes**.

```
Offset  Size  Type     Field             Description
────────────────────────────────────────────────────────────────────
 0       1    uint8    start_byte        Fixed: 0xA5
 1       1    uint8    protocol_version  0x01
 2       1    uint8    trunk_id          0x00 = Trunk A; 0x01 = Trunk B
 3       1    uint8    node_id           0x00–0x06 (globally unique)
 4       8    uint64   timestamp_us      Node-local µs from boot (monotonic)
12       4    uint32   seq               Fusion-cycle sequence number
16       4    float32  q_w               Quaternion scalar
20       4    float32  q_x               Quaternion vector x
24       4    float32  q_y               Quaternion vector y
28       4    float32  q_z               Quaternion vector z
32       4    float32  gyro_x            Calibrated angular velocity X [rad/s]
36       4    float32  gyro_y            Calibrated angular velocity Y [rad/s]
40       4    float32  gyro_z            Calibrated angular velocity Z [rad/s]
44       2    uint16   status            Health/validity bitfield (see Section 3)
46       2    uint16   crc16             CRC-16/MODBUS over bytes 0–45
────────────────────────────────────────────────────────────────────
TOTAL   48 bytes
```

No variable-length fields. No optional-field flags. The production packet is fixed-size. The parser does not make decisions based on a flags byte; it always reads 48 bytes and verifies the CRC.

PKT-REQ-001: The production packet is exactly 48 bytes. Node firmware shall not vary this length.

PKT-REQ-002: The CRC shall be the last two bytes. Any addition of fields in future versions shall increment `protocol_version`; the parser does not attempt to parse packets with an unexpected version.

---

## 3. Status Bitfield

The 2-byte status field encodes all trust and health information the Jetson needs to make a go/no-go decision on each packet.

| Bit | Name | Meaning when 1 |
|---|---|---|
| 0 | `QUATERNION_VALID` | Quaternion passed post-fusion sanity checks this cycle |
| 1 | `FILTER_INITIALIZING` | Filter has not yet settled; do not use for session cal or teleop |
| 2 | `FUSION_9AXIS` | 9-axis fusion (accel+gyro+mag) active; 0 = 6-axis (accel+gyro) |
| 3 | `SESSION_CAL_VALID` | Session T-pose calibration is valid for this session |
| 4 | `SENSOR_CAL_VALID` | NVS sensor calibration passed CRC at boot |
| 5 | `GYRO_SATURATED` | ≥ 1 gyro axis hit FSR limit this cycle |
| 6 | `ACCEL_NORM_INVALID` | Accel norm outside [0.5g, 2.0g] this cycle |
| 7 | `MAG_DISTURBANCE` | Mag norm deviates > 20% from expected this cycle |
| 8 | `MAG_UNAVAILABLE` | Magnetometer permanently unavailable this session |
| 9 | `TIMING_ANOMALY` | dt outside [0.5×, 3.0×] nominal this cycle |
| 10 | `RECAL_REQUESTED` | Node is requesting session recalibration |
| 11–12 | `FAULT_CLASS[1:0]` | 00=NOMINAL 01=WARNING 10=DEGRADED 11=FAULT |
| 13–15 | — | Reserved; always 0 |

PKT-REQ-003: `QUATERNION_VALID` shall be 1 only when FAULT_CLASS ≤ WARNING and the quaternion passed norm and NaN checks. In DEGRADED and FAULT states it is 0.

PKT-REQ-004: `FAULT_CLASS` replaces the separate STATUS_WARNING / STATUS_DEGRADED / STATUS_FAULT bits from the draft spec. The 2-bit encoding is more compact and mutually exclusive by construction.

PKT-REQ-005: The Jetson shall check `QUATERNION_VALID` and `SESSION_CAL_VALID` before using any quaternion in the teleop pipeline. A packet with either bit 0 or bit 3 cleared shall not be passed to the kinematics consumer.

---

## 4. Field Definitions and Units

| Field | Type | Units | Valid Range | Notes |
|---|---|---|---|---|
| `start_byte` | uint8 | — | 0xA5 | Fixed sync byte |
| `protocol_version` | uint8 | — | 0x01 | Increment on breaking change |
| `trunk_id` | uint8 | — | 0x00, 0x01 | |
| `node_id` | uint8 | — | 0x00–0x06 | Globally unique |
| `timestamp_us` | uint64 | µs | 0 to 2⁶⁴ | Node-local monotonic; NOT Jetson-synchronized |
| `seq` | uint32 | — | Wrapping | Monotonic per node; resets on power cycle only |
| `q_w/x/y/z` | float32 | — | Unit sphere | `|q| = 1.0`; NaN/Inf never transmitted |
| `gyro_x/y/z` | float32 | rad/s | ±34.9 | Bias-corrected; positive per right-hand rule |
| `status` | uint16 | Bitfield | — | See Section 3 |
| `crc16` | uint16 | — | — | CRC-16/MODBUS over bytes 0–45 |

PKT-REQ-006: NaN and Inf shall never appear in `q_w/x/y/z` or `gyro_x/y/z`. If the fusion pipeline produces NaN or Inf, the firmware shall set the field to 0.0, clear `QUATERNION_VALID`, and set `FAULT_CLASS` to FAULT.

PKT-REQ-007: `timestamp_us` is the node-local hardware timer value captured immediately after the SPI burst read that produced the reported quaternion. It is not the time of packet transmission. The Jetson shall not assume this timestamp is in the same domain as the Jetson's own clock.

PKT-REQ-008: `seq` increments once per fusion cycle regardless of polling rate. A node fusing at 200 Hz and polled at 100 Hz will exhibit a nominal seq gap of ≈ 2 between consecutive received packets. This is normal and expected.

---

## 5. Encoding Rules

PKT-REQ-009: All multi-byte fields are **little-endian** (least significant byte first). This is native byte order for the ESP32-C3 (RISC-V LE) and Jetson ARM64/x86-64. No byte-swapping is required on either end.

**Endianness validation:** The value `1.0f` as float32 LE = bytes `0x00 0x00 0x80 0x3F`. At offset 16 (q_w), a node transmitting identity quaternion shall produce exactly these 4 bytes. This is verified in TEST-NODE-003.

PKT-REQ-010: float32 fields are the raw 4-byte IEEE 754 representation with no scaling, compression, or fixed-point conversion.

---

## 6. CRC Algorithm

**Algorithm:** CRC-16/MODBUS (polynomial 0x8005, initial value 0xFFFF, no reflection, no final XOR).

PKT-REQ-011: CRC is computed over bytes 0–45 (all fields except the CRC field itself). The 2-byte CRC is appended at bytes 46–47, little-endian.

PKT-REQ-012: The Jetson shall verify the CRC before parsing any field. A CRC failure discards the packet. The Jetson shall not attempt partial parsing on a CRC-failed packet.

PKT-REQ-013: CRC failure rate per node shall be tracked. A rate exceeding 0.5% over any 60-second window shall be flagged as a BUS_INTEGRITY warning for that node, indicating a wiring or termination problem.

---

## 7. Poll Command Format

The Jetson sends a 6-byte poll to address one node per transaction.

```
Offset  Size  Type    Field      Description
────────────────────────────────────────────────────────────────────
 0       1    uint8   start      0xAA
 1       1    uint8   trunk_id   0x00 or 0x01
 2       1    uint8   node_id    Target node (0x00–0x06)
 3       1    uint8   cmd        0x01 = production data poll
                                 0x02 = diagnostic data poll
 4       2    uint16  crc16      CRC-16/MODBUS over bytes 0–3
────────────────────────────────────────────────────────────────────
TOTAL    6 bytes
```

PKT-REQ-014: A node shall respond only to CMD=0x01 (production) and CMD=0x02 (diagnostic) poll commands addressed to its own node_id. All other commands or mismatched node_id values shall be ignored (no response, no DE assertion).

PKT-REQ-015: CMD=0x02 (diagnostic) poll shall not be issued during active teleoperation. Diagnostic polls consume additional bus time and may disrupt the polling schedule.

---

## 8. Diagnostic Packet — On-Demand Only

A CMD=0x02 diagnostic poll returns a 48-byte production header followed by additional debug fields. The node returns the same fixed-field production header, then appends the debug block. The parser identifies it as diagnostic because CMD=0x02 was sent.

```
[Production header bytes 0–45]  48 bytes  (same format as production)
[Debug block]                   32 bytes
[crc16 over all 78 bytes]        2 bytes
TOTAL diagnostic packet         80 bytes
```

**Debug block layout (32 bytes):**

```
Offset from start  Size  Type    Field
────────────────────────────────────────────────────────────────────────
48                  4    float32  accel_x    [m/s²]
52                  4    float32  accel_y    [m/s²]
56                  4    float32  accel_z    [m/s²]
60                  4    float32  mag_x      [µT] (0.0 if MAG_UNAVAILABLE)
64                  4    float32  mag_y      [µT]
68                  4    float32  mag_z      [µT]
72                  1    uint8    accel_invalid_pct   (% of last 100 cycles)
73                  1    uint8    mag_disturbance_pct (% of last 100 mag cycles)
74                  1    uint8    gyro_sat_count      (count in last 100 cycles)
75                  1    uint8    timing_anomaly_count(count in last 100 cycles)
76                  1    uint8    missed_sample_count (count in last 100 expected)
77                  1    uint8    loop_overrun_count  (count in last 100 cycles)
78                  2    int16    temperature_x10     [0.1 °C]
────────────────────────────────────────────────────────────────────────
TOTAL debug block   32 bytes (+ 2-byte CRC appended = 80 bytes total)
```

PKT-REQ-016: The diagnostic packet CRC covers all 78 bytes (production + debug) before the CRC field. The Jetson parser uses the CMD value from the poll it just sent to determine which response length to expect (48 or 80 bytes).

PKT-REQ-017: Accel, mag, and per-counter health data are diagnostic fields. They do not appear in the production packet. Any Jetson code that references accel or mag from a production packet has a parser error.

---

## 9. Packet Parsing Rules

### 9.1 Framing

PKT-REQ-018: The Jetson parser shall expect exactly 48 bytes after issuing a CMD=0x01 poll to one node, within the response timeout window. If fewer bytes arrive, or the start_byte is not 0xA5, the parse attempt fails.

PKT-REQ-019: After a parse failure, the bus manager shall not attempt to resynchronize by scanning for 0xA5 mid-stream. The half-duplex polled protocol guarantees that bytes arriving after a poll are a single response. If the response is malformed, the transaction is a failure. The next poll begins after the timeout window.

### 9.2 Version Check

PKT-REQ-020: After CRC verification, the parser shall check `protocol_version == 0x01`. A version mismatch discards the packet and logs VERSION_ERROR. The parser shall not guess field offsets for unknown versions.

### 9.3 Node and Trunk Identity Validation

PKT-REQ-021: The received `node_id` and `trunk_id` shall match the node that was polled and the trunk on which the poll was sent. A mismatch discards the packet and logs IDENTITY_MISMATCH — this indicates address filtering failure in node firmware.

### 9.4 Quaternion Norm Check

PKT-REQ-022: After parsing, the Jetson shall verify `|q|² = q_w²+q_x²+q_y²+q_z²` is within [0.98, 1.02]. A packet outside this range shall have its `QUATERNION_VALID` flag treated as 0 regardless of the transmitted status bit, and the quaternion shall not be passed to the kinematics consumer.

---

## 10. Invalid and Stale Packet Handling

### 10.1 Invalid Conditions

| Condition | Action |
|---|---|
| CRC mismatch | Discard; increment crc_fail_count[node] |
| start_byte ≠ 0xA5 | Discard; log FRAMING_ERROR |
| protocol_version ≠ 0x01 | Discard; log VERSION_ERROR |
| node_id or trunk_id mismatch | Discard; log IDENTITY_MISMATCH |
| `|q|` outside [0.98, 1.02] | Accept packet; force QUATERNION_VALID=0; log NORM_ERROR |
| NaN or Inf in any float32 | Force QUATERNION_VALID=0; log FLOAT_ERROR; discard quaternion |

### 10.2 Stale Packet Policy

A packet is stale when the data it contains is too old to use in the teleop pipeline.

**Jetson-side staleness determination:**

The Jetson tracks `last_valid_arrival_ms[node]` (Jetson wall-clock time of last successfully parsed, CRC-passing packet from each node). A node's data is declared stale when:

```
(jetson_now_ms - last_valid_arrival_ms[node]) > STALE_THRESHOLD_MS
```

**`STALE_THRESHOLD_MS` = 50 ms** (5 polling cycles at 100 Hz). This is a fixed phase-1 value, not configurable. It is derived from the timing target: worst-case end-to-end latency is 80 ms; a node whose last valid packet arrived more than 50 ms ago cannot be part of a valid body frame.

PKT-REQ-023: Stale data shall not be passed to the kinematics consumer. The Jetson shall mark the node ABSENT/STALE and apply the appropriate degradation state.

PKT-REQ-024: The Jetson shall compute freshness on every processing cycle, not only on packet arrival. A node that last responded 200 ms ago is stale even if its last packet was valid.

---

## 11. Versioning Rules

PKT-REQ-025: `protocol_version = 0x01` is the phase-1 production format. It is frozen at the point all nodes and the Jetson parser pass TEST-NODE-003.

PKT-REQ-026: Any breaking change — field added, field removed, field reordered, CRC algorithm changed, type changed — requires incrementing `protocol_version`. Node firmware and Jetson parser shall be updated simultaneously. There is no backward-compatibility shim.

PKT-REQ-027: Non-breaking changes (bug fixes that do not alter packet structure) do not require a version increment. Firmware version is tracked separately from protocol version.

---

## 12. Chest Packet Cross-Trunk Usage

PKT-REQ-028: NODE_CHEST (node_id=0x00) transmits the same 48-byte production packet format as all other nodes. There is no special chest packet format.

PKT-REQ-029: The Jetson shall maintain a shared chest data record updated by the Trunk B bus manager on every successfully parsed, valid chest packet. The shared record contains:

```
struct ChestRecord {
    float    q_w, q_x, q_y, q_z;     // Latest valid chest quaternion
    float    gyro_x, gyro_y, gyro_z; // Latest valid chest gyro
    uint16_t status;                  // Latest status bitfield
    uint64_t node_timestamp_us;       // Timestamp from chest packet
    uint64_t jetson_arrival_ms;       // Jetson wall-clock at receipt
    bool     valid;                   // true only if all conditions below met
};
```

PKT-REQ-030: `ChestRecord.valid` is true if and only if ALL of the following hold:
1. `status.QUATERNION_VALID == 1`
2. `status.SESSION_CAL_VALID == 1`
3. `status.FILTER_INITIALIZING == 0`
4. `FAULT_CLASS ≤ WARNING` (bits 11-12 ≤ 01)
5. `(jetson_now_ms - jetson_arrival_ms) ≤ CHEST_FRESHNESS_LIMIT_MS`

**`CHEST_FRESHNESS_LIMIT_MS` = 100 ms.** This is a fixed phase-1 value. It corresponds to 10 polling cycles at 100 Hz. If the chest has not produced a valid packet within 100 ms, the Jetson declares CHEST_UNAVAILABLE and halts teleop.

PKT-REQ-031: Both arm interpretation pipelines (Trunk A left arm and Trunk B right arm) shall read from the shared ChestRecord. Each pipeline shall check `ChestRecord.valid` before computing any chest-relative orientation. A false `ChestRecord.valid` triggers CHEST_UNAVAILABLE regardless of which pipeline detected it.

---

## 13. Jetson-Side Freshness Policy

This section consolidates all freshness thresholds into one place. These values are fixed for phase 1.

| Threshold | Value | Meaning |
|---|---|---|
| `STALE_THRESHOLD_MS` | 50 ms | Per-node: data older than this is stale; node declared ABSENT/STALE |
| `CHEST_FRESHNESS_LIMIT_MS` | 100 ms | Chest-specific: beyond this, CHEST_UNAVAILABLE, teleop halts |
| `TRUNK_TIMEOUT_MS` | 500 ms | All nodes on a trunk unresponsive; trunk declared DOWN |
| Cross-trunk skew target | ≤ 8 ms | Jetson timestamps of latest Trunk A and Trunk B packets |
| Cross-trunk skew warning | 8–15 ms | Log warning; kinematics may proceed with lower confidence |
| Cross-trunk skew invalid | > 15 ms | Body frame is invalid; teleop halts for that cycle |

PKT-REQ-032: The Jetson shall compute cross-trunk skew on every processing cycle as:
```
skew_ms = |latest_trunk_a_packet_jetson_arrival_ms - latest_trunk_b_packet_jetson_arrival_ms|
```
If `skew_ms > 15 ms`, the body frame computed from this pair is invalid and shall not be used. The Jetson shall log the event and attempt recovery on the next cycle.

PKT-REQ-033: Cross-trunk skew is measured using Jetson arrival timestamps (Jetson wall-clock), not node-local timestamps. Node timestamps are used for within-node continuity checks only.

---

## 14. Requirements Summary

| ID | Requirement | Priority |
|---|---|---|
| PKT-REQ-001 | Production packet is exactly 48 bytes, fixed | REQUIRED |
| PKT-REQ-002 | CRC is last 2 bytes; version change required for any field change | REQUIRED |
| PKT-REQ-003 | QUATERNION_VALID=1 only in NOMINAL/WARNING with passing checks | REQUIRED |
| PKT-REQ-004 | FAULT_CLASS 2-bit encoding replaces individual status bits | REQUIRED |
| PKT-REQ-005 | Jetson checks QUATERNION_VALID and SESSION_CAL_VALID before consuming q | REQUIRED |
| PKT-REQ-006 | NaN/Inf never transmitted; replaced with 0.0 + FAULT | REQUIRED |
| PKT-REQ-007 | timestamp_us is sample capture time, not transmission time | REQUIRED |
| PKT-REQ-008 | Seq gap ≈ f_fusion/f_poll is normal and expected | REQUIRED |
| PKT-REQ-009 | All multi-byte fields little-endian | REQUIRED |
| PKT-REQ-010 | Float32 as raw IEEE 754; no scaling | REQUIRED |
| PKT-REQ-011 | CRC over bytes 0–45; appended at 46–47 | REQUIRED |
| PKT-REQ-012 | CRC verified before any field parsing | REQUIRED |
| PKT-REQ-013 | CRC fail rate > 0.5%/60s → BUS_INTEGRITY warning | REQUIRED |
| PKT-REQ-014 | Node responds only to CMD=0x01 and CMD=0x02 addressed to its ID | REQUIRED |
| PKT-REQ-015 | CMD=0x02 not issued during active teleoperation | REQUIRED |
| PKT-REQ-016 | Diagnostic packet CRC covers all 78 bytes | REQUIRED |
| PKT-REQ-017 | Accel/mag/counters are diagnostic fields only; not in production | REQUIRED |
| PKT-REQ-018 | Parser expects exactly 48 bytes on production poll | REQUIRED |
| PKT-REQ-019 | No mid-stream resync; failed transactions wait for next poll | REQUIRED |
| PKT-REQ-020 | protocol_version checked after CRC; mismatch discards | REQUIRED |
| PKT-REQ-021 | node_id and trunk_id validated against poll context | REQUIRED |
| PKT-REQ-022 | |q| outside [0.98, 1.02] → force QUATERNION_VALID=0 | REQUIRED |
| PKT-REQ-023 | Stale data not passed to kinematics consumer | REQUIRED |
| PKT-REQ-024 | Freshness computed every cycle, not only on packet arrival | REQUIRED |
| PKT-REQ-025 | protocol_version 0x01 frozen at TEST-NODE-003 pass | REQUIRED |
| PKT-REQ-026 | Breaking changes require version increment + simultaneous update | REQUIRED |
| PKT-REQ-027 | Non-structural bug fixes do not require version increment | REQUIRED |
| PKT-REQ-028 | Chest uses same 48-byte format as all other nodes | REQUIRED |
| PKT-REQ-029 | Jetson maintains ChestRecord shared between both arm pipelines | REQUIRED |
| PKT-REQ-030 | ChestRecord.valid requires all 5 conditions simultaneously | REQUIRED |
| PKT-REQ-031 | Both arm pipelines check ChestRecord.valid before use | REQUIRED |
| PKT-REQ-032 | Cross-trunk skew computed every cycle from Jetson arrival timestamps | REQUIRED |
| PKT-REQ-033 | Cross-trunk skew uses Jetson arrival timestamps, not node timestamps | REQUIRED |
