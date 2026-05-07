# wearable-imu-node

Real-time 9-axis IMU orientation node — 200 Hz sampling, Madgwick/Mahony AHRS fusion,
and a live 3D lab GUI. Phase 1 single-node prototype for a 7-node wearable teleoperation system.

---

## Visualizer

<p align="center">
  <img src="assets/vis_flat.jpg"       width="32%" alt="Board flat — reference position" />
  <img src="assets/vis_roll_right.jpg" width="32%" alt="Rolled right +87°" />
  <img src="assets/vis_roll_left.jpg"  width="32%" alt="Rolled left −90°" />
</p>

Each face of the 3D board is a distinct color so orientation is immediately readable
from any angle. Left panel streams live health and calibration status. Right panel shows
Euler angles, raw quaternion, gyro rates, and zeroed relative angles.
The Madgwick / Mahony buttons switch the fusion algorithm on the device in real time
with no reflash.

---

## Hardware

| Part | Details |
|---|---|
| MCU | Seeed XIAO ESP32-C3 (RISC-V, USB-CDC serial) |
| IMU | ICM-20948 9-axis (accel + gyro + mag) |
| Interface | SPI — 1 MHz |
| Power | 3.3 V via XIAO USB |

### Wiring — SPI (ICM-20948 → XIAO ESP32-C3)

```
ICM-20948 Pin    XIAO Pin    XIAO GPIO
─────────────────────────────────────
CS               D3          GPIO 5
SCK              D8          GPIO 8
MISO             D9          GPIO 9
MOSI             D10         GPIO 10
VCC              3V3         —
GND              GND         —
```

---

## Firmware

Built with **PlatformIO** (Arduino framework).

### Key settings (`include/config.h`)

| Parameter | Value |
|---|---|
| Sample rate | 200 Hz |
| Serial print rate | 50 Hz (default, adjustable via `rate <Hz>`) |
| Serial baud | 230400 |
| Accel range | ±4 g |
| Gyro range | ±500 °/s |
| SPI clock | 1 MHz |
| Madgwick β (converging) | 0.50 |
| Madgwick β (running) | 0.033 |
| Mahony Kp (converging) | 5.0 |
| Mahony Kp (running) | 0.5 |
| Mahony Ki | 0.01 |

### Libraries (`platformio.ini`)

```
adafruit/Adafruit ICM20X @ ^2.0.7
adafruit/Adafruit BusIO @ ^1.14.1
adafruit/Adafruit Unified Sensor @ ^1.1.9
```

### Flash

```bash
cd single_imu
pio run --target upload
```

---

## Serial output

Each 50 Hz print cycle emits one JSON line followed by a compact `Q:` quaternion line:

```json
{
  "seq": 1234,  "t_us": 12345678,  "dt_us": 5001,
  "accel_g":       {"x":  0.01, "y": -0.02, "z": 0.98},
  "gyro_dps":      {"x":  0.10, "y": -0.20, "z": 0.05},
  "mag_uT":        {"x": 10.10, "y": -5.20, "z": 45.3, "valid": false},
  "quat":          {"w": 0.9998, "x": 0.01, "y": -0.02, "z": 0.005},
  "euler_deg":     {"roll": 1.2, "pitch": -2.3, "yaw": 45.6},
  "euler_rel_deg": {"roll": 0.1, "pitch":  0.2, "yaw": -5.3},
  "temp_c": 28.5,
  "imu_ok": true,  "gyro_calibrated": true,  "gyro_temp_warn": false,
  "mag_calibrated": false,  "mag_disturbed": false,
  "fusion_converged": true,  "zero_set": false,
  "read_fail_count": 0,  "timing_overrun_count": 0
}
Q:0.9998,0.0100,-0.0200,0.0050
```

---

## Serial commands

Connect at 230400 baud in any terminal:

| Command | Action |
|---|---|
| `help` | List all commands |
| `status` | Full health, calibration, and fusion dump |
| `cal wizard` | Guided calibration: Gyro → Mag → Zero → Save |
| `cal gyro` | Re-run gyro bias calibration (hold still) |
| `cal mag start` | Begin magnetometer figure-8 calibration |
| `cal mag stop` | Finish mag calibration early |
| `zero` | Tare — store current orientation as reference |
| `zero clear` | Clear stored zero reference |
| `cal save` | Save all calibration to NVS flash |
| `cal clear` | Erase all stored calibration |
| `fusion madgwick` | Switch to Madgwick algorithm |
| `fusion mahony` | Switch to Mahony algorithm |
| `stream on / off` | Start / stop JSON stream |
| `rate <Hz>` | Set print rate 1–200 Hz |
| `reset fusion` | Re-initialise orientation filter |

---

## Calibration

Run once after first flash. Survives power cycles (stored in NVS flash).

```
1. Open a serial terminal at 230400 baud
2. Type:  cal wizard
3. GYRO — board flat and perfectly still for ~3 s
4. MAG  — rotate through all orientations (figure-8 motion) for 15 s
5. ZERO — hold board in your desired reference position, press Enter
6. SAVE — type:  cal save
```

**Re-run gyro cal** if temperature shifts more than 5 °C from calibration temp.  
**Re-run mag cal** when moving to a new location or near ferrous material.

---

## Visualizer

**`single_imu/host_viewer/imu_visualizer.py`** — PyQt5 + pyqtgraph GL

### Install

```bash
conda install pyqt pyqtgraph pyserial numpy
```

### Run

```bash
cd single_imu/host_viewer
python imu_visualizer.py
```

### Layout

| Panel | Contents |
|---|---|
| Top bar | Port selector · Connect/Disconnect · Madgwick/Mahony toggle · Exit |
| Left | Health (IMU, fusion, mag, timing) · Calibration status · Stream stats |
| Center | Live 3D board — rotates in real time with quaternion output |
| Right | Euler angles (large) · Quaternion WXYZ · Gyro °/s · Relative (zeroed) Euler |

### 3D board face colors

| Face | Color | Axis |
|---|---|---|
| Top | Green | +Z |
| Bottom | Cyan | −Z |
| Front | Magenta | +Y |
| Back | Yellow | −Y |
| Right | Blue | +X |
| Left | Orange | −X |

Per-session CSV logs are written alongside the script:
- `imu_session_YYYYMMDD_HHMMSS_packets.csv` — quaternion + Euler per packet
- `imu_session_YYYYMMDD_HHMMSS_events.csv`  — connect/disconnect events

---

## Project structure

```
wearable-imu-node/
├── single_imu/                      Phase 1 firmware + host tools
│   ├── platformio.ini
│   ├── include/config.h             All tunable constants
│   └── src/
│       ├── main.cpp                 Loop, command parser, orchestration
│       ├── imu_driver.cpp/h         SPI read, sensor extraction
│       ├── fusion.cpp/h             Madgwick + Mahony AHRS
│       ├── gyro_cal.cpp/h           Gyro bias calibration
│       ├── mag_cal.cpp/h            Magnetometer hard/soft iron calibration
│       ├── cal_store.cpp/h          NVS flash persistence
│       ├── health.cpp/h             Runtime health monitoring
│       └── serial_output.cpp/h      JSON stream + commands
│   └── host_viewer/
│       └── imu_visualizer.py        PyQt5 + pyqtgraph GL lab GUI
│
├── wearable_imu_sensing_spec/       Full 7-node system spec (v2.0)
│   ├── 00_system_context.md
│   ├── 01_node_hardware_architecture.md
│   ├── 02_coordinate_frames_mounting_and_body_map.md
│   ├── 03_sampling_timing_and_node_processing.md
│   ├── 04_calibration_and_session_setup.md
│   ├── 05_orientation_estimation_and_fusion.md
│   ├── 06_runtime_health_monitoring_and_faults.md
│   ├── 07_dual_rs485_network_architecture_and_bus_contract.md
│   ├── 08_packet_protocol_and_data_contract.md
│   ├── 09_node_and_network_state_machines.md
│   ├── 10_validation_and_acceptance_test_plan.md
│   └── 11_phase2_handoff_and_open_questions.md
│
└── assets/                          Screenshots
    ├── vis_flat.png
    ├── vis_roll_right.png
    └── vis_roll_left.png
```

---

## Roadmap

This repo is **Phase 1** of a 7-node wearable IMU teleoperation system:

| Phase | Status | Description |
|---|---|---|
| 1 | ✅ Done | Single-node USB firmware + 3D visualizer |
| 2 | Planned | RS-485 dual-trunk network, 7 nodes, Jetson host |
| 3 | Planned | T-pose session calibration, joint-space mapping |
| 4 | Planned | Robot actuator interface (CAN — RobStride / CubeMars) |

See `wearable_imu_sensing_spec/` for the full Phase 2–4 architecture.
