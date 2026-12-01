# PLATOON-X: Phase P5 Baseline CACC — Hardware Validation & Sim-to-Real Comparison

**Date:** November 26, 2026  
**Stage / Strategy:** `--stage p5 --strategy baseline` (Fixed Constant-Time-Headway CACC: `d0 = 0.90 m`, `h0 = 0.50 s`, `cruise_speed = 0.22 m/s`)  
**Controller:** [`rover/p5_platoon_controller.py`](file:///c:/Vishal/fil/fil/platoonx_repo/rover/p5_platoon_controller.py) · **GUI:** [`gui/p5_control_gui.py`](file:///c:/Vishal/fil/fil/platoonx_repo/gui/p5_control_gui.py)  
**Curated Logs:** [`logs/p5_baseline_r1_gui_log.json`](file:///c:/Vishal/fil/fil/platoonx_repo/logs/p5_baseline_r1_gui_log.json), [`logs/p5_baseline_r2_gui_log.json`](file:///c:/Vishal/fil/fil/platoonx_repo/logs/p5_baseline_r2_gui_log.json), [`logs/p5_baseline_r3_gui_log.json`](file:///c:/Vishal/fil/fil/platoonx_repo/logs/p5_baseline_r3_gui_log.json)

---

## 1. Hardware Run Results (`3.0 m` 3-Rover Platoon with Startup Gyro Auto-Bias)

| Rover | Samples (`Duration`) | Distance (`x_end`) | Mean / End Speed | LiDAR Gap (`start → min → end`) | RMS / Mean Gap Error (`vs d0 + h·v`) | Yaw (`min / max / end`) | Startup Gyro Bias | Max V2V Age | End State |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **R1** | `145` (`14.4 s`) | `3.0000 m` | `0.204 / 0.2241 m/s` | `2.300 → 1.871 m` | — | `-1.01° / +0.81° / -0.06°` | `-17.750 LSB` | — | `STOP (REQUESTED_STOP)` |
| **R2** | `157` (`15.6 s`) | `3.0000 m` (`x=2.000`) | `0.203 / 0.2356 m/s` | `1.028 → 0.977 → 1.011 m` | **`0.0539 m`** (`+0.0211 m`) | `-0.33° / +1.47° / +0.09°` | `-2.833 LSB` | `125.1 ms` | `STOP (REQUESTED_STOP)` |
| **R3** | `170` (`16.9 s`) | `2.9797 m` (`x=0.980`) | `0.204 / 0.2248 m/s` | `1.035 → 0.975 → 1.075 m` | **`0.0633 m`** (`+0.0499 m`) | `-0.40° / +1.01° / +0.45°` | `+6.538 LSB` | `93.7 ms` | `STOP (REQUESTED_STOP)` |

- **Safety & Reliability:** `0` collisions, `0` `CAUTION` triggers, `0` UART errors, `0` loop overruns, `0` V2V timeouts.
- **Heading-Hold Activity:** R1 trimmed `108/145` cycles (`-8..+6`), R2 trimmed `122/157` cycles (`-2..+10`), R3 trimmed `127/170` cycles (`-2..+8`).

---

## 2. Simulation vs. Real Hardware Comparison

| Metric | Offline Rover Sim (`test_rover_closed_loop.py`) | Real 3-Rover Hardware (`p5 / baseline`, `3.0 m`) | Notes |
| :--- | :---: | :---: | :--- |
| **Collision / Safety Pass** | `PASS` (0 collisions) | **`PASS`** (0 collisions, 0 cautions) | Matches simulation |
| **Minimum Clear Gap** | `0.892 m` | **`0.977 m` (R2) / `0.975 m` (R3)** | Safer margin than sim (no hard braking dip in this run) |
| **Steady Target Gap (`d0 + h·v`)** | `1.010 m` | **`1.011 m` (R2) / `1.075 m` (R3)** | R2 matches within `1 mm`; R3 trails by `+5.0 cm` |
| **RMS Gap Error** | `0.013 m` (`1.3 cm`) | **`0.054 m` (R2) / `0.063 m` (R3)** | Expected sim-to-real gap (see Section 3) |
| **Cruise Speed Tracking** | `0.220 m/s` | **`0.224 m/s` (R1)** (`0.204 m/s` mean incl. ramp) | Matches `0.22 m/s` target |
| **V2V Packet Age** | `~50 ms` mean | **`≤ 125.1 ms` (R2) / `≤ 93.7 ms` (R3)** | Real campus Wi-Fi jitter |

---

## 3. Root Causes of Sim-to-Real Differences (`1.3 cm` vs `5.4–6.3 cm` RMS)

1. **Actuator Nonlinearity (Deadband, Stiction & Integer PWM):** Simulation models a smooth first-order lag (`TAU_DRIVE = 0.25 s`); real 6-wheel skid-steer motors have static friction, gear backlash, and integer `T:11` PWM steps.
2. **Battery Voltage Sag (Especially R3):** R3 ran at `~9.6 V` vs R1/R2 at `~11.3–11.6 V`, producing less wheel torque per PWM unit and causing R3's `+5.0 cm` positive trailing bias (a great real-world test case for **FTC**!).
3. **Launch Transient & PWM Ramp:** Followers start stationary (`PWM_RAMP_UP = 18`) while R1 launches first, briefly widening the gap to `1.12 m` before CACC closes it back to `1.01 m`.
4. **Discrete Odometry & Real Wi-Fi Jitter:** `~9.7 mm/tick` wheel encoders and variable campus Wi-Fi latency (`up to 125 ms`) add measurement/phase noise absent in the point-mass simulation.
5. **2D Heading & Chassis Pull:** Simulation is strictly 1D along `x`; real rovers require active IMU `gz` heading-hold (`0.15 deg/s` deadband + startup bias calibration) to hold yaw within `±0.45°`.

