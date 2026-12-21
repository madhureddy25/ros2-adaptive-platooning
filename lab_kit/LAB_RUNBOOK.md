# PLATOON-X — Lab Runbook for the hardware week

This runbook takes you from the finished P4 distance platoon to every planned hardware experiment:
- calibration (C5, T4b);
- tests T0–T10;
- stages P5–P9: all six controllers plus `sscacc`, and the adaptive layers.

Everything runs from the laptop with one tool (`laptop/orchestrator.py`, or the window `laptop/lab_gui.py`). Each rover runs one program (`rover_main.py`).

**Verified before the lab (software-in-the-loop, real runtime code, simulated rovers):**

| Suite | Result |
|---|---|
| `tests/test_lab_units.py` | 8/8 |
| `tests/test_lab_sil.py` | 9/9 |
| Original controller-kit tests | unchanged, identical output |
| Every plan definition run in simulation | as expected |

The plans run in simulation were SMOKE, P5, P6, P7, P8, T5N, T6, T8, P9-blackout (all 7 strategies), T0SAFE, T10, T2, C5 and T1. In simulation T1 recovered the lag of the drive chain (R² 0.98) and C5 recovered the simulated motor map within 3 %. The hardware has the final say.

---

## 0. What is in the kit (`PLATOON-X_Rover_Controllers/`)

| Path | Runs on | What it is |
|---|---|---|
| `rover_main.py` | each Pi | the rover program: one command line for leader, followers and single-rover tests |
| `rover_lab/` | each Pi | runtime: ESP32 link, LD19 LiDAR driver (or your `LidarModule`), safety layer (P4 rules, C6, heartbeat), operator link, clock sync, heading hold, profiles, 10 Hz loop, simulation |
| `rover_lab/rover_calib.json` | both | per-rover calibration (PWM map, LiDAR offset, ports). Laptop tools write it; `push-calib` copies it |
| `platoonx_ctrl/` | each Pi | the controllers: 6 strategies + `sscacc`, adaptive gap, delay compensation, envelope, ACC fallback v1/v3 |
| `hw_tests/` | each Pi | `preflight.py` (T0), `lidar_probe.py` (T4b), `link_probe.py` (T3), `compute_load.py` (T9) |
| `laptop/` | laptop | `orchestrator.py`, `lab_gui.py`, `campaigns.py` (all runs as data), `analyze_runs.py`, `lab_config.json` |
| `rover_evidence.py` | laptop | T1–T8 evidence (PASS / FAIL against the Test Kit criteria) |
| `sil/sil_platoon.py` | laptop | software-in-the-loop: the same runs without hardware |
| `deploy/setup_chrony.sh` | each Pi | optional clock sync (chrony); the runtime syncs in software without it |

**Safety layer (final authority over the motors).** P4 `safe_decision()` rules in the same order:
- ESP32 telemetry age > 0.25 s;
- LiDAR stale > 0.5 s, or no valid forward return;
- LiDAR stop < 0.35 m, caution < 0.65 m (× 0.4);
- V2V-estimated gap ≤ 0.35 m;
- loop overrun > 0.25 s;
- E-stop;
- fault latch until restart;
- upstream STOP propagation.

**Changes from P4:**
- **C6:** V2V lost keeps a follower moving on the LiDAR (ACC fallback) while the LiDAR is valid; STOP after 3.0 s. Without `--fallback` it is exactly P4: STOP at 0.60 s.
- **Operator heartbeat:** every rover, the leader included, stops within 1 s if the laptop, GUI or Wi-Fi link is lost.
- **Battery:**
  - run cutoff 9.9 V, held for 1 s;
  - start gate 10.4 V, so every run starts in the same battery band;
  - each log records the battery voltage.
- **E-stop:** the packet and port are those of `p4_estop_gui.py`, so the old GUI still works. The rover zeroes the motors from the receiving thread, before the next control cycle.

---

## 1. One-time setup (≈ 1 hour)

1. **Laptop.** Copy the whole `PLATOON-X_Rover_Controllers` folder, e.g. to `C:\Vishal\fil\fil\PLATOON-X_Rover_Controllers`. Any Python ≥ 3.8 works; no packages are needed on the laptop. Then check:
   ```
   python tests/test_lab_units.py        -> LAB UNITS: ALL PASS (8/8)
   python tests/test_lab_sil.py          -> LAB SIL: ALL PASS (9/9)   (about 4 minutes)
   ```
2. **SSH keys** (PowerShell, once). Replace `<user>` with the login on the Pis:
   ```
   ssh-keygen -t ed25519            (Enter three times)
   type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh <user>@172.17.80.170 "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
   ```
   Repeat for `.126` (R2) and `.171` (R3).
3. **`laptop/lab_config.json`:** set `ssh_user` (the Pi login; default `pi`) and check the three IPs. `distance` is the leader's travel in metres (default 3.0 m, as in P4 Stage 4); use `--distance` on any plan.
4. **Connection and code.** `deploy` copies the kit to `~/platoonx_lab` on every Pi, installs `pyserial` if missing and runs the unit tests there.
   ```
   python laptop/orchestrator.py check-ssh      -> 3 x PASS
   python laptop/orchestrator.py deploy         -> 3 x PASS
   ```
5. **Stop old programs on the Pis.** Ports 5000 and 5005 must be free:
   ```
   ssh <user>@<ip> "pkill -f p4_distance_platoon.py; pkill -f p5_platoon_controller.py; pkill -f rover_main.py"
   ```
6. **LiDAR.** The built-in LD19 driver finds the port by itself (`/dev/ttyUSB*`, `/dev/ttyACM*`).
   - To use your P3-validated `LidarModule` instead, put these in that rover's block of `rover_lab/rover_calib.json`, then run `push-calib`:
     - `"lidar_backend": "lab"`;
     - `"lab_lidar_module": "<module name>"`;
     - `"lab_lidar_path": "/home/<user>/<folder of p4_distance_platoon.py>"`.
   - The ESP32 port is `/dev/ttyAMA0` (P4).
7. **Clock (optional but best).** Run on each Pi, then check with `chronyc tracking`; the offset should be below 3 ms.
   ```
   R1:        sudo bash ~/platoonx_lab/deploy/setup_chrony.sh server
   R2, R3:    sudo bash ~/platoonx_lab/deploy/setup_chrony.sh client 172.17.80.170
   ```
   Without chrony, the followers measure their offset to R1 in software at every start. Each run's `_meta.json` records the clock mode:
   - `wall` or `ping`: good;
   - `arrival`: no sync. Do not use that run for T3, T5 or T6 numbers.
8. **Batteries.** Charge every rover above **10.4 V** resting. R3 ended P4 at 9.89 V.

---

## 2. Floor rules (read once, apply every run)

- **E-stop**, any of:
  - the big red **E-STOP ALL** button or the **SPACE bar** in `lab_gui.py`;
  - **Ctrl+C** in the orchestrator window;
  - `python laptop/orchestrator.py estop`;
  - the old P4 GUI.
- **Heartbeat.** The orchestrator and the GUI send it automatically. If the laptop sleeps or the Wi-Fi drops, every rover stops within 1 s. Disable laptop sleep for the session.
- **New stage ladder:** wheels clear → one follower → three rovers. Use `orchestrator.py run --rovers R1,R2 ...` for the one-follower step.
- **Lane.** Tape marks every 0.5 m. Film every platoon run from the side with a tape measure in frame. Rovers coaxial, gaps 0.90 m bumper to bumper (the start gate checks ±0.15 m with the LiDAR).
- **Before START.** The orchestrator prints the **SETUP** line of every run and waits for Enter. Re-place the rovers before each run.
- **Battery.** Recharge when a rover reports below about 10.4 V (it will refuse to start) — don't wait for the 9.9 V cutoff.

---

## 3. The week, day by day

Run times: about 20–40 s per run, plus re-placing the rovers (1–2 min). Count about 2.5 min per platoon run and 1.5 min per single-rover run.

### Day 1 — set-up checks, safety, calibration (≈ 4 h)

| Step | Command (laptop, in the kit folder) | Set-up | Pass when |
|---|---|---|---|
| T0 pre-flight + T9 | `python laptop/orchestrator.py preflight --with-tests` | all rovers on, LiDAR sees something | no FAIL on any rover. T9 compute load: every strategy p99 < 50 ms |
| T0 safety faults | `python laptop/orchestrator.py plan T0SAFE --rovers R1` (then R2, R3) | **wheels clear on the stand**, a box about 1 m in front | each run ends STOP with the injected reason: LiDAR stale, ESP32 stale, loop overrun, low battery |
| T10 E-stop + link loss | `python laptop/orchestrator.py plan T10 --rovers R1` (then R2, R3), then `python laptop/analyze_runs.py t10` | wheels clear | STOP `OPERATOR_ESTOP` (orchestrator prints the round trip); STOP `OPERATOR_LINK_LOST` within 1.0 s + 1 cycle |
| T4b LiDAR ↔ tape | `python laptop/orchestrator.py lidarcal --rover R2 --write` (each rover), then `python laptop/orchestrator.py push-calib` | flat target square to the rover at 0.4 / 0.6 / 0.8 / 1.0 / 1.5 / 2.0 m from the **front bumper** | max residual < 10 mm; the sensor-to-bumper offset is now applied, and safety distances are bumper distances |
| C5 PWM map | `python laptop/orchestrator.py plan C5 --rovers R1`, then `python laptop/analyze_runs.py pwmfit --rover R1 --write` (each rover), then `push-calib` | one rover on the floor, 4 m clear | fit residual < 5 PWM; record `pwm_per_mps` and deadband (replaces the one-point 263 / 10) |

### Day 2 — rover dynamics and the real link (≈ 4 h)

| Step | Command | Set-up | Pass when |
|---|---|---|---|
| T1 actuator lag (**A1**) | `python laptop/orchestrator.py plan T1 --rovers R2` (8 runs per rover), then `python rover_evidence.py lag lab_logs/t1_R2_steps_s*_R2.csv` | one rover on the floor | τ + dead time ≤ 0.49 s and R² > 0.9 (the steps stay in 0.10–0.22 m/s so the PWM cap never saturates) |
| T2 braking (**A2**) | `python laptop/orchestrator.py plan T2 --rovers R1` (each rover), then `python rover_evidence.py brake lab_logs/t2a_*_R?.csv` and `... lab_logs/t2b_*_R?.csv` | one rover on the floor | T2a is the commanded −0.6 m/s² stop; T2b is the PWM-cut stop (the safety STOP). Ratio leader / follower ≤ 1, or the printed extra gap fits in the margin |
| T3 / P5b native link (**A4**) | `python laptop/orchestrator.py probe --duration 60` (3×), then `--duration 600` (soak) | rovers in their places, no motion | INFO: loss, one-way and round-trip p50 / p95 / max, outages > 0.5 s (FAIL if any outage > 12 s); AP, channel and signal recorded |

### Day 3 — P5 baseline and P6 (the thesis 2×2 on hardware) (≈ 3 h)

| Step | Command | Runs |
|---|---|---|
| smoke | `python laptop/orchestrator.py plan SMOKE --echo` (watch every line) | 1 |
| P5 CTH / CACC | `python laptop/orchestrator.py plan P5` | 5 (2 cruise, 3 dip) |
| P6 2×2 | `python laptop/orchestrator.py plan P6` | 40 = {fixed, adaptive h} × {no compensation, compensation} × {100 ms + 5 % loss, 200 ms keep-every-2} × 5 seeds |
| analysis | `python laptop/analyze_runs.py runs --stage P6` → `lab_results/runs_P6_summary.md` | RMS spacing error and min gap per arm (thesis expectation: adaptive + compensation best) |

### Day 4 — envelope, fallback, nominal switching, data faults (≈ 3 h)

| Step | Command | Runs | Evidence |
|---|---|---|---|
| P7 envelope | `plan P7` | 3 (delay ramp 0 → 300 ms → 0) | band / speed cap follow the age (`h`, `band`, `v_cap` columns) |
| P8 / T5 fallback (**A5**) | `plan P8` | 20: blackout 1.5 / 2.5 s, leader brakes inside it, fallback on / off | fallback on: 0 contacts, switch by age (`rover_evidence.py switch lab_logs/p8_fbon_bo25_s1_R2.csv`); fallback off: P4 V2V_TIMEOUT STOP (expected, safe) |
| T5 nominal | `plan T5N` | 5 | `rover_evidence.py switch lab_logs/t5n_nominal_cruise_s1_R2.csv --nominal` → no cross-check switch |
| T8 data faults (**A8**) | `plan T8` | 6 | pos: `+corr` cycles (`corr_cycles` > 0), gap holds; vel: one cross-check switch to ACC (`by_cross_check` ≥ 1; the T5 hand-back verdict does not apply to T8) |

### Day 5 — string stability and the six controllers (≈ 4–5 h)

| Step | Command | Runs | Evidence |
|---|---|---|---|
| T6 string stability (**A6**) | `plan T6` | 10 (`sscacc` and `baseline`, dip) | `rover_evidence.py string --run lab_logs/t6_sscacc_dip_s1`: sscacc peak and L2 ratios ≤ 1.10 |
| P9 six controllers + sscacc | `plan P9 --seeds 1-3` (63 runs), then `--seeds 4-5` if time allows | 7 strategies × {nominal, degraded 100 ms + 5 %, blackout 2.5 s} | `analyze_runs.py runs --stage P9` → RMS error, min gap, string ratios, jerk, time in ACC, V2V age, messages saved (event) |

### Days 6–7 — repeats, missing runs, evidence

- Repeat any run with problems: `plan P9 --only p9_dmpc_bo_s2`, or resume with `--from <run_id>`.
- Evidence records for the safety case: `python rover_evidence.py all --run lab_logs/<run_id> --json evidence/<run_id>.json`.
- Tables: `python laptop/analyze_runs.py runs` (all stages) → `lab_results/`.

---

## 4. What every run leaves behind (laptop: `lab_logs/`)

| File | Contents |
|---|---|
| `<run_id>_R1.csv` / `_R2.csv` / `_R3.csv` | one row per 0.1 s cycle; the `RunLogger` columns plus raw LiDAR, ESP32 age, heartbeat age, speed reference, leader target, V2V sent, upstream state, phase |
| `<run_id>_R?_meta.json` | full configuration: arguments, controller parameters, calibration, injector profile, clock mode and offset, Wi-Fi link, code hash, start position and gap, battery |
| `<run_id>_R?_summary.json` | outcome, first safety latch, distance, minimum LiDAR gap, loop timing, V2V statistics, injector drops |
| `<run_id>_console.txt` | the rovers' console output |
| `<run_id>_R?_esp32.jsonl.gz` | **raw**: every ESP32 line at its full rate (wheel ticks, gyro, accelerometer, battery, …) and every motor command sent; monotonic + wall time per line |
| `<run_id>_R?_lidar.jsonl.gz` | **raw**: every full 360° LD19 scan (angle, mm, intensity) with the computed front / rear gap (built-in LD19 driver only) |
| `session_<date>.csv` | one line per run: outcomes, minimum gaps, batteries, problems |
| `orchestrator_<date>.txt` | everything the orchestrator printed that day (setup lines, live status, results) |
| `preflight_R?_<time>.json` | each pre-flight result |
| `_prev/<run_id>_<time>/` | earlier attempts of a repeated run id — nothing is overwritten (same on the rovers in `~/platoonx_lab/logs/_prev/`) |
| `rover_backup/R?/` | `python laptop/orchestrator.py pull-all`: full copy of each rover's log folder, aborted runs included. Run it at the end of every lab day |

Read a raw file: `from rover_lab.rawlog import read_records; recs = read_records("lab_logs/<file>.jsonl.gz")` (it also reads a file cut off by a crash). Any gzip tool opens them too.

---

## 5. Acceptance criteria (Test Kit + plan Part D)

| Test | Assumption | Criterion |
|---|---|---|
| T0 | — | pre-flight without FAIL; injected faults stop with the right reason |
| T1 | A1 | τ + dead time ≤ 0.49 s, R² > 0.9 |
| T2 | A2 | follower decelerates at least as hard as its predecessor, or the deficit fits the gap margin |
| T3 | A4 | INFO; FAIL only for an outage > 12 s |
| T4 / T4b | A3 | LiDAR valid ≥ 98 %; p99.9 \|LiDAR − odometry gap\| < half the cross-check tolerance; calibration residual < 10 mm |
| T5 | A5 | switch by age ≤ 1.0 s + 1 cycle; hand-back ≤ 1.5 s + 2 cycles; no cross-check switch in nominal runs |
| T6 | A6 | sscacc peak and L2 ratios ≤ 1.10 (qualitative at 0.2 m/s) |
| T7 | A7 | LiDAR clear gap > 0.35 m in every run; every STOP explained |
| T8 | A8 | pos: `+corr` engages, the gap does not drop by the fault size; vel: cross-check switch to ACC |
| T9 | — | every strategy p99 < 50 ms; no loop overrun in any run (`overruns` in the summaries) |
| T10 | — | E-stop: STOP on the first packet, zero command written in the receiving thread; link loss: STOP within 1.0 s + 1 cycle |
| P5 | — | steady gap error < 5 cm; min gap > 0.35 m; no sustained oscillation |
| P6 | — | adaptive + compensation: lowest RMS gap error and largest min gap in every condition |
| P8 | — | fallback on: 0 contacts, min gap > 0.35 m |
| P9 | — | the comparison table; 0 contacts |

---

## 6. Troubleshooting

| Message | Meaning and fix |
|---|---|
| `START GATE FAILED: battery 10.1 V < start gate 10.4 V` | charge the rover. Bench-only override: `--start-battery 10.0` |
| `START GATE FAILED: LiDAR forward return` | nothing in the cone 90.4° ± 15° within 8 m. Put a target or wall ahead; R1 needs it too (P4 rule) |
| `START GATE FAILED: V2V from the predecessor` | the predecessor is not running, or its packets do not arrive: check its console, the IPs and the firewall. The orchestrator starts R1, then R2, then R3 |
| `START GATE FAILED: start gap 1.20 m is not 0.90 +- 0.15 m` | re-place the rover (bumper-to-bumper gap 0.90 m) |
| `START received but no operator heartbeat` | arm the heartbeat in the GUI, or start runs through the orchestrator |
| `V2V_TIMEOUT` right after START | the other rover stopped or packets are blocked; with fallback on, the follower stops only after 3 s |
| `UDP ports in use` (pre-flight) | an old P4 / P5 script still runs: use the `pkill` line from section 1, step 5 |
| `WARNING: no clock synchronisation` | R1's program was not running when the follower started, or UDP 5007 is blocked. Re-run; do not use the run for T3, T5 or T6 |
| `LIDAR_NO_VALID_FORWARD_RETURN` during a T10 bench run | the bench plans already pass `--lidar-required off`; otherwise put a box in front |
| rover does not move after START (PWM below about 15) | run C5 first: the PWM map is still the one-point default |

---

## 7. Command reference

```
python laptop/orchestrator.py plans                          list all plans and run counts
python laptop/orchestrator.py plan <NAME> [--seeds 1-5] [--rovers R2] [--from RUN] [--only TEXT] [--distance 3.0] [--dry]
python laptop/orchestrator.py run --run-id my_test --rovers R1,R2 --args "--profile cruise --strategy dmpc"
python laptop/orchestrator.py probe --duration 60            T3
python laptop/orchestrator.py lidarcal --rover R2 --write    T4b
python laptop/orchestrator.py push-calib | preflight | deploy | check-ssh | estop
python laptop/lab_gui.py                                     operator window (plans, E-stop, live status)
python laptop/analyze_runs.py runs [--stage P6] | pwmfit --rover R2 --write | t10
python rover_evidence.py lag|brake|comm|sensor|switch|string|safety|all ...
python sil/sil_platoon.py --plan P8 --limit 4                rehearse any plan in simulation
```

By hand on a Pi (rover order R1 → R2 → R3, then START from the GUI):

```
cd ~/platoonx_lab
python3 rover_main.py --rover R2 --run-id test1 --profile cruise
python3 rover_main.py --help
```
