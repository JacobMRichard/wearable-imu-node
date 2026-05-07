# 01 — Node Hardware Architecture
## Wearable IMU Teleoperation Sensing Subsystem
### Document Version: 2.0 | Status: DRAFT | Date: 2026-04-03

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [Single-Node Block Diagram](#2-single-node-block-diagram)
3. [Node Bill of Materials (Block Level)](#3-node-bill-of-materials-block-level)
4. [Component Roles and Interface Definitions](#4-component-roles-and-interface-definitions)
5. [Sensor-to-MCU Interface](#5-sensor-to-mcu-interface)
6. [MCU-to-Transceiver Interface](#6-mcu-to-transceiver-interface)
7. [Required Local Nonvolatile Storage](#7-required-local-nonvolatile-storage)
8. [Node Power Architecture](#8-node-power-architecture)
9. [Board-Level Constraints and Assumptions](#9-board-level-constraints-and-assumptions)
10. [Why Each Node Is Architecturally Identical but Semantically Different](#10-why-each-node-is-architecturally-identical-but-semantically-different)
11. [Repeated-Node Deployment Notes for 7 Total Nodes](#11-repeated-node-deployment-notes-for-7-total-nodes)
12. [Node In-Scope / Out-of-Scope Table](#12-node-in-scope--out-of-scope-table)
13. [Hardware Risks and Open Issues](#13-hardware-risks-and-open-issues)
14. [Node-Level Requirements Summary](#14-node-level-requirements-summary)

---

## Canonical Output Contract

> **Each ESP node transmits the latest fused, timestamped, health-qualified orientation quaternion and calibrated angular-rate vector for its locally mounted IMU, expressed in a world-referenced frame. Mounting correction, session calibration, chest-relative interpretation, joint angle extraction, teleoperation mapping, and safety logic are performed exclusively on the Jetson.**

---

## 1. Purpose and Scope

This document defines the hardware and firmware-visible hardware architecture of a single wearable sensing node. All 7 nodes in the system are hardware-identical at the component level; semantic differentiation (body segment assignment, trunk membership, node ID) is provided through stored configuration, not hardware differences.

This document covers hardware interfaces, nonvolatile storage requirements, power assumptions, and board-level constraints. It does not cover software implementation details (see `03_sampling_timing_and_node_processing.md`) or calibration procedures (see `04_calibration_and_session_setup.md`).

---

## 2. Single-Node Block Diagram

```
╔══════════════════════════════════════════════════════════════════╗
║                  WEARABLE SENSING NODE                           ║
║                                                                  ║
║  ┌─────────────────────────────┐                                 ║
║  │      ICM-20948 IMU          │                                 ║
║  │                             │                                 ║
║  │  Accel: 3-axis, 16-bit      │                                 ║
║  │  Gyro:  3-axis, 16-bit      │◄──── I²C (400 kHz)            ║
║  │  Mag:   3-axis, 16-bit      │      or SPI (up to 7 MHz)      ║
║  │  (AK09916 embedded)         │                                 ║
║  │                             │                                 ║
║  │  INT pin ──────────────────►│  (data-ready interrupt)         ║
║  └─────────────────────────────┘                                 ║
║                │                                                 ║
║          I²C / SPI bus                                           ║
║                │                                                 ║
║                ▼                                                 ║
║  ┌─────────────────────────────────────────────────────────┐    ║
║  │              XIAO ESP32-C3                               │    ║
║  │                                                          │    ║
║  │  CPU: RISC-V 160 MHz (single core)                       │    ║
║  │  RAM: 400 KB SRAM                                        │    ║
║  │  Flash: 4 MB (program + NVS)                             │    ║
║  │                                                          │    ║
║  │  Tasks:                                                  │    ║
║  │    ├─ IMU polling task                                    │    ║
║  │    ├─ Madgwick fusion task                                │    ║
║  │    ├─ Health monitoring task                              │    ║
║  │    └─ RS-485 comm task                                    │    ║
║  │                                                          │    ║
║  │  NVS (nonvolatile storage):                               │    ║
║  │    ├─ sensor_cal_v{N}.bin                                │    ║
║  │    ├─ mounting_meta_v{N}.bin                             │    ║
║  │    └─ node_config.bin                                    │    ║
║  │                                                          │    ║
║  │  GPIO: DE/RE control for THVD1450D                        │    ║
║  │  UART: TX/RX to THVD1450D                                │    ║
║  └─────────────────────────────────────────────────────────┘    ║
║                │                                                 ║
║           UART (TX/RX) + GPIO (DE/RE)                            ║
║                │                                                 ║
║                ▼                                                 ║
║  ┌─────────────────────────────┐                                 ║
║  │      THVD1450D              │                                 ║
║  │  RS-485 Transceiver         │                                 ║
║  │                             │──────────────── A/B diff pair  ║
║  │  DE: direction enable       │  (to RS-485 trunk bus)          ║
║  │  RE: receive enable         │                                 ║
║  │  (typically DE=~RE)         │                                 ║
║  └─────────────────────────────┘                                 ║
║                                                                  ║
║  Power:                                                          ║
║    ├─ VCC_NODE (3.3 V regulated, from wearable supply)           ║
║    └─ GND                                                        ║
╚══════════════════════════════════════════════════════════════════╝
                │
                │ RS-485 trunk (A or B differential pair)
                ▼
        Jetson Orin Nano Super (bus master)
```

---

## 3. Node Bill of Materials (Block Level)

| Component | Part Number | Function | Qty per Node | Notes |
|---|---|---|---|---|
| IMU | Adafruit ICM-20948 breakout (or bare ICM-20948) | 9-axis inertial + magnetic sensing | 1 | Adafruit module includes bypass caps and voltage regulator |
| MCU | Seeed Studio XIAO ESP32-C3 | Local compute, fusion, RS-485 comm | 1 | 3.3 V I/O; 4 MB flash; USB for programming |
| RS-485 transceiver | THVD1450D | Half-duplex RS-485 bus interface | 1 | 3.3 V compatible; ±35 V bus fault protection |
| Bus termination | 120 Ω resistor | RS-485 line termination | At bus endpoints only | Not on all nodes; only at physical trunk endpoints |
| Decoupling capacitors | 100 nF, 10 µF | Power supply filtering | 2–3 per node | Located at VCC pins of ICM-20948 and THVD1450D |
| Pull-up/pull-down resistors | 560 Ω (typ.) | RS-485 failsafe biasing | At bus endpoints only | Ensures defined bus state when no driver active |
| Connector | Board-to-wire | RS-485 trunk connection, power in | 1 | Specific connector TBD by mechanical team |

**Total system BOM (sensing subsystem only):**
- 7 × ICM-20948
- 7 × XIAO ESP32-C3
- 7 × THVD1450D
- 2 × trunk termination sets (120 Ω + failsafe resistors at Jetson end and far node end per trunk)

---

## 4. Component Roles and Interface Definitions

### 4.1 ICM-20948

The ICM-20948 is the sole sensor on the node. It provides all inertial and magnetic raw data. The XIAO ESP32-C3 reads this data over I²C or SPI.

**Sensor outputs used:**
- `ACCEL_XOUT_H/L`, `ACCEL_YOUT_H/L`, `ACCEL_ZOUT_H/L` — 16-bit twos-complement accelerometer
- `GYRO_XOUT_H/L`, `GYRO_YOUT_H/L`, `GYRO_ZOUT_H/L` — 16-bit twos-complement gyroscope
- `EXT_SLV_SENS_DATA_00` through `EXT_SLV_SENS_DATA_05` — AK09916 magnetometer data (6 bytes, via ICM-20948 I²C master or DMP)
- `TEMP_OUT_H/L` — internal temperature (for gyro temperature compensation, logged but not primary output)

**Register access model:** The XIAO firmware reads sensor registers directly via the ICM-20948 I²C/SPI interface in polling mode or interrupt-triggered mode. DMP is not used; all fusion computation is in the XIAO firmware.

**INT pin usage:** The ICM-20948 INT1 output may be connected to a XIAO GPIO and configured to fire on data-ready at the desired sample rate. This provides jitter-free sample timing. If not used, firmware must poll at sufficient rate to avoid sample aliasing.

NODE-REQ-001: The INT pin shall be used for data-ready notification at the configured accel/gyro sample rate to minimize timing jitter in the sensor acquisition loop.

### 4.2 XIAO ESP32-C3

The XIAO ESP32-C3 is the computational core. All firmware runs on this device. Its resource envelope governs all computational budget decisions.

**Resource constraints that firmware must respect:**

| Resource | Total Available | Budget for Fusion/Comm | Notes |
|---|---|---|---|
| CPU | 160 MHz single-core RISC-V | ≤ 70% sustained load | Headroom for future features and transient peaks |
| SRAM | 400 KB | 64 KB for filter state + buffers | Remaining for FreeRTOS, stack, etc. |
| Flash (program) | 4 MB | ≤ 1 MB for firmware | Remaining for NVS partition |
| Flash (NVS) | ~512 KB (configurable) | Calibration, config data | Must survive 100,000+ erase cycles for multi-session operation |
| UART speed | Up to 5 Mbps | ≤ 1 Mbps for RS-485 | Set to match bus speed in `07_dual_rs485_network_architecture` |

**GPIO allocation (minimum required):**

| GPIO Function | Direction | Notes |
|---|---|---|
| IMU SDA/SCL (I²C) or MOSI/MISO/SCK/CS (SPI) | Bidirectional | See Section 5 |
| IMU INT (data ready) | Input | Edge-triggered interrupt |
| THVD1450D DE/RE | Output | Direction control; typically DE tied high = transmit, low = receive; or driven dynamically |
| UART TX → THVD1450D DI | Output | RS-485 transmit data |
| UART RX ← THVD1450D RO | Input | RS-485 receive data |
| Status LED (optional) | Output | Debug/status indicator; may be omitted in production |

### 4.3 THVD1450D

The THVD1450D is a half-duplex RS-485 transceiver. Its role is purely physical-layer translation between the XIAO UART signals and the RS-485 differential bus.

**Key electrical parameters:**
- Supply: 3.3 V (matches XIAO I/O)
- Data rate: up to 40 Mbps; operating at ≤ 1 Mbps for this system
- Driver output: ±1.5 V differential minimum (RS-485 standard compliant)
- Receiver threshold: ±200 mV differential (standard)
- Bus fault protection: ±35 V absolute maximum on A/B pins
- Fail-safe: receiver output is HIGH when bus is open, shorted, or terminated without driver (THVD1450D provides fail-safe by design)

**Direction control:** DE (Driver Enable) and RE (Receiver Enable) are logically inverted in most RS-485 transceivers: when DE=1, transmitter is active; when RE=0, receiver is active. For half-duplex operation, DE and ~RE are typically tied together and driven by one XIAO GPIO. Node is in receive mode by default; switches to transmit only when sending a response packet.

NODE-REQ-002: The transceiver direction control GPIO shall default to receive mode (DE=0, RE=0 → receiver active) when idle. The firmware shall drive transmit mode only for the minimum duration required to send one response packet.

---

## 5. Sensor-to-MCU Interface

### 5.1 Interface: SPI

The IMU ↔ ESP interface is **SPI**. I²C is not used in this system. This is a fixed architectural decision (SYS-REQ-018).

**Rationale:** SPI burst reads complete in ~16 µs at 7 MHz vs. ~350 µs for I²C at 400 kHz. The 22× speed advantage fits the acquisition cycle comfortably within the 5 ms budget at 200 Hz and eliminates the risk of acquisition-loop overrun due to slow bus reads.

NODE-REQ-001 (revised): The XIAO ESP32-C3 shall communicate with the ICM-20948 exclusively over SPI. The ICM-20948 SPI CS pin shall be driven by a dedicated XIAO GPIO, SPI mode 0 (CPOL=0, CPHA=0), clock ≤ 7 MHz per ICM-20948 datasheet.

NODE-REQ-002 (revised): I²C shall not be used as the IMU interface in production firmware. Any prototype I²C implementation shall be replaced with SPI before bench acceptance testing.

### 5.2 Register Read Sequence (per acquisition cycle)

For each acquisition cycle, the firmware shall perform a burst read of the following registers in one transaction:

**Accel + Gyro burst (14 bytes, registers 0x2D–0x3F on user bank 0):**
- ACCEL_XOUT_H, ACCEL_XOUT_L (2 bytes)
- ACCEL_YOUT_H, ACCEL_YOUT_L (2 bytes)
- ACCEL_ZOUT_H, ACCEL_ZOUT_L (2 bytes)
- TEMP_OUT_H, TEMP_OUT_L (2 bytes)
- GYRO_XOUT_H, GYRO_XOUT_L (2 bytes)
- GYRO_YOUT_H, GYRO_YOUT_L (2 bytes)
- GYRO_ZOUT_H, GYRO_ZOUT_L (2 bytes)

**Magnetometer (AK09916, 8 bytes per read, lower rate than accel/gyro):**
Read via ICM-20948 I²C master or external I²C access after bank switch. ST1, HXL, HXH, HYL, HYH, HZL, HZH, ST2 (8 bytes).

NODE-REQ-003: Accel and gyro shall be read in a single burst transaction to minimize inter-axis time skew. The time skew between accel and gyro samples in one burst is negligible at SPI speeds but must not be fragmented into separate per-axis transactions.

---

## 6. MCU-to-Transceiver Interface

### 6.1 UART Configuration

| Parameter | Value | Notes |
|---|---|---|
| Baud rate | TBD (see `07_dual_rs485...`) | Recommended range: 115200–1,000,000 bps |
| Data bits | 8 | |
| Stop bits | 1 or 2 | 2 recommended for RS-485 at higher baud rates |
| Parity | None | CRC used at packet level instead |
| Flow control | None | Direction controlled by DE/RE GPIO |

### 6.2 Direction Turnaround Timing

Half-duplex RS-485 requires the transmitting device to control the DE/RE line. The XIAO must:

1. Assert DE = 1 (transmit) before the first byte of the response packet
2. Transmit the complete response packet via UART
3. Wait for the UART transmit buffer to drain completely (all bytes shifted out)
4. De-assert DE = 0 (receive) before the next expected character from the bus master

NODE-REQ-004: The firmware shall guarantee that DE is de-asserted no later than one bit period after the last stop bit of the response packet has been transmitted. Failure to de-assert DE promptly causes the node's driver to fight incoming traffic from the master, corrupting the bus.

NODE-REQ-005: The firmware shall use the UART TXFIFO EMPTY interrupt or equivalent mechanism to detect transmission completion before de-asserting DE. Polling-based delays are not acceptable due to variable latency.

### 6.3 Bus State When Idle

When the node is not transmitting, DE = 0 (receiver enabled). The node UART receive buffer shall remain active and the firmware shall be prepared to receive a poll request from the Jetson master at any time during the active polling window.

---

## 7. Required Local Nonvolatile Storage

The XIAO ESP32-C3 uses its onboard flash (4 MB) for both firmware and nonvolatile data storage. The NVS partition (ESP-IDF NVS or equivalent) must store the following data across power cycles:

### 7.1 Sensor Calibration Data (`sensor_cal`)

Stores the result of the per-sensor calibration procedure (see `04_calibration_and_session_setup.md`, Section A).

| Field | Type | Description |
|---|---|---|
| `cal_version` | uint16 | Calibration data format version |
| `cal_timestamp` | uint32 | Unix seconds of last calibration |
| `gyro_bias_x/y/z` | float32 × 3 | Gyro bias in rad/s |
| `accel_offset_x/y/z` | float32 × 3 | Accelerometer zero-g offset in m/s² |
| `accel_scale_x/y/z` | float32 × 3 | Accelerometer scale factors (dimensionless) |
| `mag_hard_iron_x/y/z` | float32 × 3 | Magnetometer hard-iron offset in µT |
| `mag_soft_iron_matrix` | float32 × 9 | Magnetometer soft-iron 3×3 correction matrix |
| `cal_valid` | uint8 | 0x00 = invalid; 0xA5 = valid |
| `cal_checksum` | uint32 | CRC-32 over all above fields |

NODE-REQ-006: Sensor calibration data shall be written to NVS with a CRC-32 check. On boot, the firmware shall verify the CRC before using stored calibration. If CRC fails, the node shall boot in uncalibrated state and report `CAL_SENSOR_INVALID` in its status flags.

NODE-REQ-007: Sensor calibration data format versioning shall be supported. If the stored `cal_version` does not match the firmware's expected version, the node shall treat the calibration as invalid and report accordingly.

### 7.2 Mounting Metadata (`mounting_meta`)

Stores metadata about the most recently validated mounting configuration (see `04_calibration_and_session_setup.md`, Section B).

| Field | Type | Description |
|---|---|---|
| `mount_version` | uint16 | Mounting metadata format version |
| `mount_timestamp` | uint32 | Unix seconds of last mounting record |
| `node_id` | uint8 | Configured node ID |
| `trunk_id` | uint8 | Configured trunk ID |
| `segment_id` | uint8 | Configured body segment ID |
| `mount_notes_len` | uint8 | Length of notes field |
| `mount_notes` | char[32] | Human-readable mounting notes (e.g., "L_UPPER, strap 3cm from shoulder") |
| `mount_valid` | uint8 | 0x00 = invalid; 0xA5 = valid |
| `mount_checksum` | uint32 | CRC-32 over all above fields |

NODE-REC-003: The mounting metadata is informational. It does not store a mounting transform quaternion — that is computed during session calibration, not stored permanently. The purpose of this record is to provide context for logs and to flag if a node has never been configured with a known mounting assignment.

### 7.3 Node Configuration (`node_config`)

Stores the node's identity and firmware configuration.

| Field | Type | Description |
|---|---|---|
| `config_version` | uint16 | Configuration format version |
| `node_id` | uint8 | Globally unique node ID (0–6) |
| `trunk_id` | uint8 | Trunk assignment (0 = Trunk A, 1 = Trunk B) |
| `segment_id` | uint8 | Body segment ID (enum: CHEST, L_UPPER, L_FORE, L_WRIST, R_UPPER, R_FORE, R_WRIST) |
| `fw_version_major` | uint8 | Firmware version |
| `fw_version_minor` | uint8 | |
| `fw_version_patch` | uint8 | |
| `uart_baud_rate` | uint32 | Configured RS-485 baud rate |
| `accel_fsr` | uint8 | Accelerometer full-scale range code |
| `gyro_fsr` | uint8 | Gyroscope full-scale range code |
| `fusion_beta` | float32 | Madgwick beta parameter |
| `config_checksum` | uint32 | CRC-32 |

NODE-REQ-008: Node ID, trunk ID, and segment ID shall be stored in NVS and verified on boot. A node with an invalid or unconfigured node_config shall not respond to bus polls and shall indicate its unconfigured state via the status LED (if present).

NODE-REQ-009: Baud rate, FSR settings, and Madgwick beta parameter shall be configurable via the node_config NVS record. Hard-coding these values in firmware is not acceptable.

---

## 8. Node Power Architecture

### 8.1 Assumptions

NODE-ASM-002: Each node is powered from a shared wearable power supply (specific supply architecture TBD by mechanical/power team). The sensing subsystem specification assumes a regulated 3.3 V supply available at each node connector.

NODE-ASM-003: Power delivery to each node is independent (separate wires per node or a shared power rail with adequate gauge for peak current). The RS-485 trunk cable does not carry power.

### 8.2 Estimated Per-Node Power Budget

| Component | Typical Current | Notes |
|---|---|---|
| ICM-20948 (full operation) | ~3.5 mA | Accel + gyro + mag active |
| XIAO ESP32-C3 (active, WiFi off) | ~40–80 mA | CPU active, no WiFi/BT |
| THVD1450D (receive mode) | ~0.5 mA | |
| THVD1450D (transmit mode, brief) | ~3 mA peak | During response packet only |
| **Estimated node total** | **~50–85 mA @ 3.3 V** | ~165–280 mW per node |

**System total (7 nodes):** ~350–600 mW. Power supply sizing is out of scope for this document; this estimate is provided for power subsystem design reference.

NODE-ASM-004: WiFi and Bluetooth on the XIAO ESP32-C3 shall be disabled in firmware. These radios are not used in this architecture and their enabling would significantly increase power consumption and may cause radio-frequency interference with sensor readings.

---

## 9. Board-Level Constraints and Assumptions

NODE-ASM-005: Board layout is not specified in this document. The following physical constraints must be respected in any board or module design:

1. **IMU placement:** The ICM-20948 shall be mounted as rigidly as possible to the body-facing side of the node PCB or enclosure. Mechanical flexibility between the IMU and the body attachment point corrupts orientation estimates.

2. **I²C/SPI trace length:** Traces between XIAO and ICM-20948 shall be kept short (< 5 cm) to avoid signal integrity issues at SPI frequencies.

3. **RS-485 differential pair:** A/B lines shall be a matched-impedance twisted pair. Stub length from the node to the trunk bus shall be minimized (< 1 cm for high-speed operation; acceptable at ≤ 1 Mbps but shorter is better).

4. **Decoupling:** 100 nF ceramic capacitors shall be placed within 2 mm of the VCC pins of the ICM-20948 and THVD1450D.

5. **XIAO programming:** The XIAO ESP32-C3 USB interface shall be accessible without disassembly for initial firmware flashing and debug. Production update via RS-485 bootloader is desirable but out of scope for phase 1.

6. **Ground plane:** A continuous ground plane on at least one PCB layer is required to minimize ground impedance and reduce IMU noise coupling.

7. **Enclosure:** Nodes shall be enclosed in a protective, body-safe housing. The ICM-20948 shall be in a known, fixed orientation relative to the enclosure's external reference surface (the surface that contacts the strap/body).

NODE-REQ-010: The orientation of the ICM-20948 within the node enclosure shall be documented as part of the mounting metadata. This orientation defines the sensor frame relative to the node enclosure frame. It is fixed at assembly time and must not change without a sensor calibration update.

---

## 10. Why Each Node Is Architecturally Identical but Semantically Different

All 7 nodes share the same hardware design, firmware binary, and firmware execution model. This is a deliberate architectural choice for the following reasons:

**Maintainability.** A single firmware binary reduces the risk of version skew between nodes. All 7 nodes are updated simultaneously with the same binary, simplifying field maintenance.

**Testability.** A single node can be bench-tested and validated before deployment. All 7 nodes exhibit the same electrical and computational behavior, so bench validation covers the full fleet.

**Spare inventory.** A spare node can be substituted for any failed node without a distinct hardware or firmware variant.

**Configuration via NVS.** Node identity (ID, trunk, segment) is stored in NVS and written during a one-time provisioning step. The firmware reads NVS at boot to determine its role. This cleanly separates "what the hardware does" from "where it is deployed."

**Semantic differentiation:** Despite identical hardware and firmware, each node plays a semantically different role:
- NODE_CHEST produces the global body reference; its data has system-wide downstream dependencies.
- Left arm nodes (Trunk A) are isolated from the body reference at the bus level.
- Right arm nodes (Trunk B) share a bus with NODE_CHEST.

These semantic differences are entirely handled by the Jetson-side consumer, not by the node firmware. The node firmware's job is always: sense, fuse, packetize, respond. It does not know how its output will be consumed.

---

## 11. Repeated-Node Deployment Notes for 7 Total Nodes

### 11.1 Provisioning Procedure

Each node must be provisioned before deployment with the following NVS records:
- `node_config`: node_id, trunk_id, segment_id, baud_rate, FSR settings, fusion parameters
- `sensor_cal`: must be performed after provisioning (see `04_calibration_and_session_setup.md`)
- `mounting_meta`: filled after first mounting to body

**Provisioning tool:** A USB serial terminal or dedicated provisioning firmware utility is required. Production provisioning scripts are out of scope for this document.

### 11.2 Node ID Assignment

| Node ID | Segment | Trunk |
|---|---|---|
| 0x00 | Chest (NODE_CHEST) | Trunk B |
| 0x01 | Left Upper Arm (NODE_L_UPPER) | Trunk A |
| 0x02 | Left Forearm (NODE_L_FORE) | Trunk A |
| 0x03 | Left Wrist (NODE_L_WRIST) | Trunk A |
| 0x04 | Right Upper Arm (NODE_R_UPPER) | Trunk B |
| 0x05 | Right Forearm (NODE_R_FORE) | Trunk B |
| 0x06 | Right Wrist (NODE_R_WRIST) | Trunk B |

NODE-REQ-011: Node IDs shall be globally unique across both trunks. A node ID shall identify a specific body segment role, not merely a position on a given trunk. See `07_dual_rs485_network_architecture_and_bus_contract.md` for rationale.

### 11.3 Firmware Update Strategy

All 7 nodes run the same firmware binary. Updates shall be applied as follows (initial phase):
- Via XIAO USB connector with esptool.py
- Power-cycle to apply

RS-485 over-the-air update is a desirable future feature but is not in scope for this sensing-layer phase.

---

## 12. Node In-Scope / Out-of-Scope Table

| Item | In Scope for Node | Out of Scope for Node |
|---|---|---|
| IMU raw data acquisition | Yes | |
| Sensor calibration (bias, scale) | Yes | |
| Madgwick fusion | Yes | |
| Quaternion output | Yes | |
| Health/fault flag generation | Yes | |
| RS-485 response on poll | Yes | |
| NVS calibration persistence | Yes | |
| Timestamp generation | Yes | |
| Sequence number generation | Yes | |
| Session calibration procedure | Node performs T-pose wait; computation on Jetson | |
| Cross-node data fusion | | Jetson |
| Chest-relative arm normalization | | Jetson |
| Robot joint command generation | | Jetson |
| Motion limiting | | Jetson |
| Actuator protocol | | Jetson |
| Bus master/polling control | | Jetson |
| WiFi/BT communication | | Not used |
| Real-time clock | Monotonic counter only (relative time) | Absolute time from Jetson if needed |
| GUI or display | | Not applicable |

---

## 13. Hardware Risks and Open Issues

| ID | Risk | Severity | Mitigation |
|---|---|---|---|
| HW-RISK-001 | ICM-20948 magnetic sensitivity: the IMU is sensitive to nearby ferromagnetic materials and current-carrying conductors. Cable routing near power wires may cause magnetometer disturbance. | High | Route power conductors separately from node; document minimum separation. Rely on IMU-only (accel+gyro) mode when magnetic quality is low. |
| HW-RISK-002 | XIAO ESP32-C3 single-core processor may not sustain 100 Hz fusion + RS-485 + NVS simultaneously within timing budget | Medium | Profile on real hardware at target rates. Consider using FreeRTOS priority assignment with fusion as highest priority. |
| HW-RISK-003 | Flash wear from frequent NVS writes | Low | Sensor calibration is written infrequently. Session calibration results are NOT written to NVS (only held in RAM). NVS wear leveling in ESP-IDF handles routine use. |
| HW-RISK-004 | Mechanical coupling between node enclosure and body: vibration at the strap attachment point may excite IMU noise above the accelerometer noise floor | Medium | Characterize vibration spectrum during intended operation. Apply low-pass filter (inherent in Madgwick) to reject high-frequency vibration. |
| HW-RISK-005 | RS-485 bus contention: if a node fails to de-assert DE promptly, it will corrupt bus traffic | High | Enforce DE de-assertion via TXFIFO EMPTY interrupt (NODE-REQ-005). Hardware: THVD1450D includes thermal shutdown protection. |
| HW-OQ-001 | Is SPI or I²C preferred for final board layout? | — | Resolve at PCB design phase |
| HW-OQ-002 | What is the mechanical enclosure and strap design? | — | Resolve at mechanical design phase; affects IMU mounting orientation documentation |
| HW-OQ-003 | Is over-the-air firmware update via RS-485 required for this phase? | — | Resolve before firmware freeze |
| HW-OQ-004 | What is the wearable power supply architecture? | — | Resolve at power subsystem design phase |

---

## 14. Node-Level Requirements Summary

| ID | Requirement | Priority |
|---|---|---|
| NODE-REQ-001 | INT pin shall be used for data-ready timing | REQUIRED |
| NODE-REQ-002 | DE shall default to receive; transmit only during response packet | REQUIRED |
| NODE-REQ-003 | Accel and gyro shall be burst-read in a single transaction | REQUIRED |
| NODE-REQ-004 | DE shall be de-asserted ≤ 1 bit period after last stop bit | REQUIRED |
| NODE-REQ-005 | TXFIFO EMPTY interrupt shall gate DE de-assertion | REQUIRED |
| NODE-REQ-006 | NVS sensor calibration shall include CRC-32 verification on boot | REQUIRED |
| NODE-REQ-007 | Sensor calibration format versioning shall be supported | REQUIRED |
| NODE-REQ-008 | Node ID, trunk ID, segment ID shall be stored in NVS and verified on boot | REQUIRED |
| NODE-REQ-009 | Fusion and sensor parameters shall be configurable via NVS, not hard-coded | REQUIRED |
| NODE-REQ-010 | IMU orientation within enclosure shall be documented in mounting metadata | REQUIRED |
| NODE-REQ-011 | Node IDs shall be globally unique across both trunks | REQUIRED |
| NODE-ASM-002 | 3.3 V regulated supply assumed at each node | ASSUMPTION |
| NODE-ASM-004 | WiFi and Bluetooth shall be disabled | REQUIRED |
| NODE-REC-001 | SPI preferred over I²C for sensor interface | RECOMMENDED |
