# PLATOON-X — Complete Hardware Handoff Guide (Start Here)

**Last Updated:** December 1, 2026  
**Purpose:** Everything calibrated, validated, and ready on the 3-rover PLATOON-X fleet (**R1, R2, R3**) so a teammate can continue immediately without starting from scratch.

---

## 1. Fleet Hardware & Calibrated Constants

| Rover | Role | IP | SSH User | Python Venv | Odometry (`ticks/m`) | Gyro Z Bias (`LSB`) | PWM Slope / Deadband | LiDAR Offset (`CAD`) |
| :---: | :--- | :--- | :---: | :--- | :---: | :---: | :---: | :---: |
| **R1** | Leader | `172.17.80.170` | `ws` | `/home/ws/ugv_rpi/ugv-env/bin/python3` | `104.00` | `-18.3574` | `209.60 / 25.23` | `0.0618 m` (`61.8 mm`) |
| **R2** | Follower 1 | `172.17.80.126` | `ws` | `/home/ws/ugv_rpi/ugv-env/bin/python3` | `103.50` | `-5.4588` | `208.25 / 9.18` | `0.0618 m` (`61.8 mm`) |
| **R3** | Follower 2 | `172.17.80.171` | `ragul` | `/home/ragul/ugv_env/bin/python3` | `103.03` | `+4.7229` | `170.23 / 28.48` | `0.0618 m` (`61.8 mm`) |

- **Compute:** 3× **Raspberry Pi 5 Model B Rev 1.0 (4 GB RAM)** + Waveshare 6-Wheel ESP32 Chassis (`/dev/ttyAMA0 @ 115200`, `T:900` init, `T:11` PWM, `T:1001` @ ~20 Hz).
- **LiDAR:** STL-19P / LD19 (`/dev/ttyACM0 @ 230400`, `10 Hz`, `90.4° ± 15°` forward cone, `61.8 mm` behind front bumper).
- **Dimensions:** `252.4 × 230.42 × 254.33 mm` (full details in [`reports/ROVER_SPECIFICATION.md`](reports/ROVER_SPECIFICATION.md)).
- **R3 Jupyter Autostart:** Configured via `@reboot /home/ragul/start_jupyter_r3.sh` (port `8888`, fixed token).

---

## 2. What Is Already Completed & Proven on Hardware

| Milestone | Result | Report / Logs |
| :--- | :--- | :--- |
| **P1–P2 Calibration** | Odometry CPM, gyro biases, IMU `±4g`, PWM-to-speed maps, OTA V2V benchmark (`0%` loss, `9.9 Hz`) | `reports/FLEET_ODOMETRY_CALIBRATION_REPORT.md`, `reports/HARDWARE_CALIBRATION_LOG.md`, `logs/p1_*`, `logs/p2_*` |
| **P3 Safety Stack** | `SafetyGuard` fault latching, stale-LiDAR `STOP` in `465–504 ms`, obstacle stop (`9.7 mm` overshoot), ESP32 `~3.0 s` hardware watchdog | `reports/PLATOON_X_P3_VALIDATION_REPORT.md`, `logs/p3_*` |
| **P4 Distance Platoon** | 3 rovers, `3.0 m`, `0` UART errors, `0` overruns, gap error `-1.3 cm` (R2) / `+5.2 cm` (R3), IMU heading-hold | `reports/PLATOON_X_P4_VALIDATION_REPORT.md`, `logs/p4_*` |
| **P5 Baseline CACC** | 3 rovers (`3.0 m` & `5.0 m` cruise), RMS gap `4.7–6.3 cm`, yaw `-0.33° / +0.41° / +1.09°` | `reports/PLATOON_X_P5_BASELINE_REPORT.md`, `logs/p5_baseline_*` |
| **P5 Event-Triggered** | 3 rovers (`5.0 m` cruise), **`44.7%–46.6%` V2V TX saved**, RMS gap `5.7–6.1 cm`, `0` timeouts | `logs/p5_event_*` |
| **`lab_kit` T0 + T9 Preflight** | **3/3 PASS** (`10.0–10.3 Hz` `ld19` LiDAR, `20 Hz` ESP32, `dmpc` p99 `0.26–0.41 ms`, all unit/closed-loop tests PASS on all 3 Pis) | `lab_kit/lab_logs/preflight_2026-12-01_console.txt` |
| **`lab_kit` SMOKE** | **3/3 `DONE`** (`R1: 3.08 m`, `R2: 3.02 m`, `R3: 2.99 m`, clock ping sync `0.6 ms` uncertainty, 45-col CSVs + meta + summary pulled) | `lab_kit/lab_logs/smoke_baseline_cruise_s1_*`, `session_2026-12-01.csv` |

---

## 3. How to Continue Immediately (Remaining Tests)

1. **Place Rovers on Floor:** `R3 Front → R2 Rear = 0.90 m`, `R2 Front → R1 Rear = 0.90 m`, `3.5–4.0 m` clear ahead of `R1` (wall/box within `7 m`).
2. **Launch Operator GUI** (from `lab_kit/`):
   ```powershell
   python lab_kit\laptop\lab_gui.py
   ```
   *(On Windows, ensure Windows Firewall allows incoming UDP `5010` for the Python executable you use.)*
3. **Remaining Campaigns (in order):**
   - `P5` (`dip` runs) → `P6` (2×2 Adaptive `h` × Delay Comp) → `P7` (Envelope) → `P8` (ACC Blackout Fallback) → `T8` (Position/Velocity Data Faults) → `T6` (`sscacc` String Stability) → `P9` (All 7 Strategies: `baseline, event, dmpc, consensus, ftc, marl, sscacc`) → Solo `T1` (Lag), `T2` (Braking), `T10` (Heartbeat/E-Stop).
   - Full timed schedule and expected behaviors: [`reports/TOMORROW_4HR_LAB_GUIDE.md`](reports/TOMORROW_4HR_LAB_GUIDE.md).
4. **Generate Paper Tables & Evidence:**
   ```powershell
   cd lab_kit
   python laptop\analyze_runs.py runs
   python rover_evidence.py all --run lab_logs\<run_id> --json evidence\<run_id>.json
   ```

---

## 4. Folder Structure

- `lab_kit/` — Full patched & SIL-verified lab orchestrator, `lab_gui.py`, `rover_main.py`, `platoonx_ctrl/` (all 7 strategies + `FallbackV3` + `DisturbanceInjector` + `RunLogger`), `rover_evidence.py`, and `lab_logs/`.
- `rover/` & `gui/` — Standalone validated P4 & P5 hardware controllers and E-Stop GUIs.
- `platoonx_ctrl/` & `tests/` — Pure-Python controller package and offline tests.
- `reports/` — All engineering specs, calibration logs, phase validation reports (P1–P5), and the 4-hour test guide.
- `logs/` — Complete curated calibration, safety, P4, and P5 baseline/event run logs.
