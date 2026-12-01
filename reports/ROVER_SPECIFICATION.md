# PLATOON-X UGV Rover — Complete Hardware, Sensor & Control Specification

**Platform:** Waveshare 6-Wheel UGV Rover (`main_type = 2`, `module_type = 0`, `sbc_version = 0.93`)  
**Fleet Units:** **R1** (`172.17.80.170`) · **R2** (`172.17.80.126`) · **R3** (`172.17.80.171`)

---

## 1. Compute, Microcontroller & Power Architecture

| Subsystem | Specification / Verified Parameter |
| :--- | :--- |
| **Onboard SBC** | Raspberry Pi 5 Model B Rev 1.0 (4 GB RAM, verified live on R1, R2 & R3) |
| **Low-Level Controller** | Waveshare ESP32 Chassis Controller |
| **SBC ↔ ESP32 Interface** | UART `/dev/ttyAMA0` @ `115200` baud, JSON line protocol |
| **ESP32 Init Command** | `{"T": 900, "main": 2, "module": 0}` |
| **ESP32 Motor Command** | `{"T": 11, "L": <int>, "R": <int>}` (open-loop PWM, range `0–255`, forward-only in platoon stack) |
| **ESP32 Telemetry Stream** | `T:1001` at **~19.8 Hz** (`L`, `R`, `ax`, `ay`, `az`, `gx`, `gy`, `gz`, `mx`, `my`, `mz`, `odl`, `odr`, `v`) |
| **ESP32 Hardware Watchdog** | Auto-cuts motors **`~3.0 s`** after `T:11` command cessation or serial-link loss (`2.987–3.070 s` measured) |
| **Battery Pack** | 3S Li-Ion (`v` in `T:1001` reported in centivolts, e.g., `1142` = `11.42 V`; software safety cutoff `9.6–10.2 V` nominal, `8.0 V` deep-bench override) |

---

## 2. Sensors & Perception

### 2.1 360° 2D LiDAR — STL-19P / LD19 (DTOFS)
- **Interface:** USB-Serial (`/dev/ttyACM0`, auto-detected across `/dev/ttyACM*`, `/dev/ttyCH*`, `/dev/ttyUSB*`) @ `230400` baud.
- **Protocol:** `0x54` packet header, `47`-byte frames (`12` points/frame), **~10 Hz** rotation rate (`9.94 Hz` measured).
- **Calibrated Mounting Geometry:**
  - **Forward Bumper Normal:** `90.4°` (raw LiDAR coordinates)
  - **Forward Safety Cone:** `90.4° ± 15.0°` (`75.4°` to `105.4°`)
  - **Chassis Self-Mask:** `230.0°` to `314.0°` for `dist < 0.15 m`
  - **Valid Range Window:** `0.08 m` (near-field parallax cutoff) to `12.0 m`
- **Precision:** `±1 mm` indoor repeatability (`LidarModule`).

### 2.2 6-DOF IMU + 3-Axis Magnetometer (via ESP32 `T:1001`)
- **Accelerometer (`ax`, `ay`, `az`):** `±4 g` full scale (`8192 LSB/g` nominal; `8143–8190 LSB` measured at `1 g`).
- **Gyroscope (`gx`, `gy`, `gz`):** `16.4 LSB/(deg/s)` sensitivity (`0.50 deg/s` stationary deadband applied in `update_yaw_deg()`).
- **Magnetometer (`mx`, `my`, `mz`):** 3-axis raw readings streamed in `T:1001`.

### 2.3 Wheel Encoders (`odl`, `odr` via ESP32 `T:1001`)
- **Calibrated Resolution:** `~103–104 ticks/m` (`~9.6–9.7 mm/tick` ground resolution).
- **Zero-Motion Drift:** `0` ticks over `60 s` stationary check across all three units.

### 2.4 Stereo RGB-D Camera (Optional / R1 Tested)
- **Model:** Luxonis OAK-D Lite (`03e7:2485`, Intel Movidius Myriad X VPU, DepthAI `v2.28.0.0`, USB 2.0/3.0).
- **Role:** Semantic vision / AprilTag / MJPEG (`640×360 @ 25 FPS`); **not** used for longitudinal gap safety due to passive stereo depth jumps (`±0.4 m` to `34 m` on uniform indoor surfaces).

---

## 3. Per-Rover Empirical Calibration Table

| Parameter | R1 (`172.17.80.170`) | R2 (`172.17.80.126`) | R3 (`172.17.80.171`) | Source |
| :--- | :---: | :---: | :---: | :--- |
| **Odometry (`ticks/m`)** | `104.00` | `103.50` | `103.03` | P2 / P4 Calibration |
| **Gyro Z Bias (`LSB`)** | `-18.3574` | `-5.4588` | `+4.7229` | [`p1_2_fleet_gyro_calibration.json`](file:///c:/Vishal/fil/fil/logs/p1_2_fleet_gyro_calibration.json) |
| **PWM Slope (`PWM / (m/s)`)** | `209.60` | `208.25` | `170.23` | [`p2_3_to_6_motion_calibration.json`](file:///c:/Vishal/fil/fil/platoonx_repo/logs/p2_3_to_6_motion_calibration.json) |
| **PWM Deadband (`PWM`)** | `25.23` | `9.18` | `28.48` | [`p2_3_to_6_motion_calibration.json`](file:///c:/Vishal/fil/fil/platoonx_repo/logs/p2_3_to_6_motion_calibration.json) |

---

## 4. Network, Control Loop & Safety Envelope

| Parameter | Value | Description |
| :--- | :---: | :--- |
| **Control Loop Rate** | `10 Hz` (`0.10 s`) | Synchronous `ESP32Link` + `LidarModule` + UDP V2V cycle |
| **V2V UDP Port** | `5000` | Unicast JSON state (`R1→R2,R3`, `R2→R3,R1`, `R3→R2`) |
| **E-Stop UDP Port** | `5005` | Dedicated desktop GUI `{"type":"ESTOP","target":"ALL\|R1\|R2\|R3"}` |
| **Cruise Speed (`ROVER`)** | `0.22 m/s` | Nominal P5–P7 cruise target (`a_min = -0.60`, `a_max = +0.30 m/s²`) |
| **Standstill Gap (`d0`) / Headway (`h0`)** | `0.90 m` / `0.50 s` | Effective gap at `0.22 m/s`: `1.01 m` (matches P4 `1.00 m` target) |
| **Yaw Heading-Hold** | `KP = 2.5 PWM/deg` | Differential trim clamped to `±12 PWM`; `0, 0` on `STOP` |
| **LiDAR Safety Thresholds** | `STOP < 0.35 m`, `CAUTION < 0.65 m` | `CAUTION` scales PWM to `40%`; `STOP` latches until restart |
| **Watchdog Timeouts** | ESP32 `0.25 s`, LiDAR `0.50 s`, V2V `0.60 s`, Loop `0.25 s` | Fail-closed `SafetyGuard(latch_faults=True)`; in P7, V2V loss switches to LiDAR `SensorACC` while LiDAR remains valid |

---

## 5. Mechanical Dimensions (From CAD Drawing)

| Dimension | Measurement |
| :--- | :---: |
| **Overall Length (tire-to-tire)** | `252.4 mm` (`0.252 m`) |
| **Chassis Plate Length** | `243.18 mm` |
| **Overall Width** | `230.42 mm` (`0.230 m`) |
| **Overall Height (with pan-tilt tower)** | `254.33 mm` (`0.254 m`) |
| **Deck Height / Ground Clearance** | `89.74 mm` / `25.13 mm` |
| **Track Width / Wheelbase (outer axles)** | `159.98 mm` / `168.22 mm` |
| **Inner Wheel-to-Wheel Clearance** | `126 mm` |
| **LiDAR-to-Front-Bumper Offset** | `61.8 mm` (`0.0618 m`, set as `lidar_offset_m` in `rover_calib.json`) |
| **Clear-Gap Frame (`vehicle_length`)** | `0 m` (all gaps are bumper-to-bumper: `gap_clear = lid.gap - 0.0618`) |

