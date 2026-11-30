# PLATOON-X — Tomorrow's 3–4 Hour High-Yield Lab Execution Guide

**Lab Kit Location:** [`platoonx_repo/lab_kit/`](file:///c:/Vishal/fil/fil/platoonx_repo/lab_kit/LAB_RUNBOOK.md)  
**Pre-Configured For Your Fleet:**
- Per-rover SSH logins & Python venvs (`ws@172.17.80.170`, `ws@172.17.80.126`, `ragul@172.17.80.171`)
- P2-fitted PWM maps (`R1: 209.6/25.2`, `R2: 208.3/9.2`, `R3: 170.2/28.5`) & P3-validated `LidarModule` backend
- Validated 5 m heading-hold (`0.15 deg/s` deadband, `Kp = 3.5`, `±14 PWM`, saturation headroom, live startup `gz` bias calibration)
- `T:900` + `T:131` ESP32 initialization, `1.0 s` operator heartbeat fail-safe on **R1/R2/R3**, `9.9 V` debounced battery cutoff, `10.4 V` start gate

---

## 0. First 15 Minutes — One-Time Setup (Run in PowerShell)

```powershell
cd C:\Vishal\fil\fil\platoonx_repo\lab_kit

# 1. Disable laptop sleep for the session!
# 2. Generate SSH key once (skip if ~/.ssh/id_ed25519 already exists)
if (!(Test-Path "$env:USERPROFILE\.ssh\id_ed25519.pub")) { ssh-keygen -t ed25519 }

# 3. Copy SSH key to all 3 rovers (enter password once per rover)
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh ws@172.17.80.170    "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh ws@172.17.80.126    "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh ragul@172.17.80.171 "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"

# 4. Verify passwordless SSH + deploy lab kit + push pre-filled calibration
python laptop\orchestrator.py check-ssh
python laptop\orchestrator.py deploy
python laptop\orchestrator.py push-calib
```

*(Optional — best clock accuracy: run `sudo bash ~/platoonx_lab/deploy/setup_chrony.sh server` on R1 and `client 172.17.80.170` on R2/R3. Without chrony, the kit automatically uses UDP 5007 software ping sync and logs `clock_mode: "ping"`.)*

**Emergency Stop Always Available:** `SPACE` in `laptop/lab_gui.py`, `Ctrl+C` in `orchestrator.py`, or `python laptop\orchestrator.py estop`.

---

## 1. Timed 3.5-Hour Research Schedule (Maximum Thesis Evidence)

| Time | Block | Command (`cd C:\Vishal\fil\fil\platoonx_repo\lab_kit`) | Time Est. | What It Proves |
| :--- | :--- | :--- | :---: | :--- |
| **0:15–0:30** | **T0 + T9** Pre-flight & Compute | `python laptop\orchestrator.py preflight --with-tests` | 10 min | All sensors, batteries `> 10.4 V`, all 7 controllers `< 50 ms` p99 on Pi 5 |
| **0:30–0:45** | **T10** E-Stop & Link-Loss *(wheels clear)* | `python laptop\orchestrator.py plan T10 --rovers R1` *(repeat R2, R3)*<br>`python laptop\analyze_runs.py t10` | 15 min | E-stop stops on first packet; R1/R2/R3 stop within `1.0 s` if laptop link drops |
| **0:45–1:00** | **T4b** LiDAR ↔ Tape Offset | `python laptop\orchestrator.py lidarcal --rover R2 --write` *(repeat R1, R3)*<br>`python laptop\orchestrator.py push-calib` | 15 min | Measures exact LiDAR-to-bumper offset (`< 10 mm` residual) so `0.35 m` is true bumper gap |
| **1:00–1:30** | **T1** Lag (**A1**) & **T2** Braking (**A2**) | `python laptop\orchestrator.py plan T1 --rovers R2 --seeds 1-4`<br>`python laptop\orchestrator.py plan T2 --rovers R1,R2,R3 --seeds 1-3` | 30 min | Identifies drive lag `τ + dead_time ≤ 0.49 s` (**A1**) & leader-vs-follower braking (**A2**) |
| **1:30–1:40** | **T3** Native Wi-Fi Link (**A4**) | `python laptop\orchestrator.py probe --duration 60` | 5 min | Logs native Wi-Fi one-way delay, jitter, loss, AP/RSSI (**A4**) |
| **1:40–1:55** | **SMOKE + P5** Baseline & Dip | `python laptop\orchestrator.py plan SMOKE --echo`<br>`python laptop\orchestrator.py plan P5` | 15 min | Verifies 3-rover platoon cruise + speed dip (`0.22 → 0.10 → 0.22 m/s`) |
| **1:55–2:30** | **P6** Thesis 2×2 *(Adaptive × Comp)* | `python laptop\orchestrator.py plan P6 --seeds 1-2` *(16 runs)* | 35 min | Proves adaptive `h` + delay compensation achieves lowest RMS error under degraded link |
| **2:30–2:55** | **P7** Envelope + **P8/T5** Blackout (**A5**) | `python laptop\orchestrator.py plan P7 --seeds 1-2`<br>`python laptop\orchestrator.py plan P8 --seeds 1-2` *(8 runs)* | 25 min | Proves link bands/speed cap (`P7`) and CACC → LiDAR ACC survival during blackout (`P8`) |
| **2:55–3:15** | **T8** Data Faults (**A8**) & **T6** String Stability (**A6**) | `python laptop\orchestrator.py plan T8 --seeds 1-2` *(4 runs)*<br>`python laptop\orchestrator.py plan T6 --seeds 1-2` *(4 runs)* | 20 min | Proves `+corr` on position fault & ACC switch on velocity fault (`T8`); `sscacc` damping (`T6`) |
| **3:15–3:45** | **P9** 7-Strategy Benchmark | `python laptop\orchestrator.py plan P9 --seeds 1` *(21 runs — add `--seeds 2` if time/battery remains)* | 30 min | Head-to-head table across all 7 strategies (`baseline, event, dmpc, consensus, ftc, marl, sscacc`) |
| **3:45–4:00** | **Generate All Evidence & Tables** | `python laptop\analyze_runs.py runs`<br>`python rover_evidence.py lag lab_logs\t1_*_R2.csv`<br>`python rover_evidence.py brake lab_logs\t2a_*_R?.csv` | 10 min | Outputs `lab_results/runs_*_summary.md` and safety-case PASS/FAIL records |

*(Note: You already have P2-fitted PWM maps pre-loaded in `rover_calib.json`. Only run `plan C5` if a rover feels sluggish or fails to move at low PWM during `SMOKE`.)*

---

## 2. What Physical Behaviors to Expect on the Floor (Good vs. Abort)

| Test | Setup | Normal / Expected Physical Behavior | Hit `SPACE` (E-Stop) If... |
| :--- | :--- | :--- | :--- |
| **T0SAFE** | **Wheels raised off floor** on stand, box `1 m` ahead | Wheels spin gently for a few seconds, then **stop abruptly** and stay stopped for each injected fault (`LIDAR_STALE`, `ESP32_STALE`, `OVERRUN`, `LOW_BATTERY`). | Wheels keep spinning after fault injection or restart on their own. |
| **T10** | **Wheels raised off floor** | Test 1: wheels stop **instantly** when orchestrator sends E-stop. Test 2: orchestrator pauses heartbeat → wheels stop within **~1.0 s** (`OPERATOR_LINK_LOST`). | Wheels keep spinning `> 1.5 s` after heartbeat stops. |
| **T4b** | Stationary rover, flat cardboard/wall moved to `0.4, 0.6, 0.8, 1.0, 1.5, 2.0 m` from **front bumper** | No wheel motion. Terminal prints measured vs tape distance and saves `lidar_offset_m` (`~2–4 cm` expected). | Residual `> 15 mm` (re-check target is flat and square to front). |
| **T1** | Solo rover on floor, `4 m` clear | Rover cruises forward (`0.10–0.22 m/s`) while **visibly speeding up and slowing down in small random steps every ~1 s** until `3.5 m`. | Rover drifts off the lane or approaches wall `< 0.5 m`. |
| **T2** | Solo rover on floor, `4 m` clear | Cruises at `0.20 m/s`, then executes either a **controlled deceleration (`T2a`)** or an **abrupt PWM-cut stop (`T2b`, stops within `2–5 cm`)**. | Rover fails to brake cleanly. |
| **SMOKE / P5** | 3 rovers coaxial, **`0.90 m`** bumper-to-bumper (`±0.15 m`) | **Cruise:** R1 ramps smoothly to `0.22 m/s`; R2 and R3 follow smoothly keeping `~1.0 m` gap; all 3 stop cleanly at `3.0 m`.<br>**Dip:** R1 visibly slows down to half speed (`0.10 m/s`) mid-run then speeds back up; R2 & R3 slow down and speed up smoothly behind it. | Any rover drifts out of the LiDAR cone or closes below `0.45 m`. |
| **P6 (2×2)** | 3 rovers coaxial, `0.90 m` gaps | **Fixed + no-comp arms:** R2/R3 will look slightly **sluggish/oscillatory** during the dip (bigger gap swing).<br>**Adaptive + comp arms:** R2/R3 **open their gap slightly (~`1.1–1.2 m`)** as injected delay rises and track the dip much more smoothly. | Gap closes below `0.45 m` on the uncompensated arm (expected to be tighter than adaptive, never collide). |
| **P7** | 3 rovers coaxial, `0.90 m` gaps | As the delay ramps `0 → 300 ms → 0`, R2/R3 smoothly **widen their gap** and **cap their speed** (moving noticeably slower in `CRITICAL`), then recover when delay drops. | Sudden jerky braking or uncommanded stop. |
| **P8 / T5** | 3 rovers coaxial, `0.90 m` gaps | **Fallback OFF (`fboff`):** `0.6 s` into the blackout, R2/R3 **halt immediately** (`V2V_TIMEOUT` — expected!).<br>**Fallback ON (`fbon`):** During the `1.5 s` / `2.5 s` blackout while R1 slows down, R2 & R3 **keep moving smoothly on LiDAR ACC** without stopping, maintain `> 0.7 m` gap, and seamlessly hand back to CACC when V2V returns. | R2 or R3 accelerates into R1 during the blackout (`< 0.45 m`). |
| **T8** | 3 rovers coaxial, `0.90 m` gaps | **Position fault (`pos`):** R1 broadcasts fake `+0.5 m` position → R2/R3 detect the mismatch vs LiDAR, engage **`+corr`** (LiDAR-corrected CACC), and **do NOT lunge forward** into R1.<br>**Velocity fault (`vel`):** R1 broadcasts fake speed → R2/R3 cross-check trips and **switches cleanly into LiDAR ACC**, keeping a safe gap. | R2 lunges toward R1 by `0.5 m` (means `+corr` did not engage). |
| **T6** | 3 rovers coaxial, `0.90 m` gaps | During the speed dip: **`baseline`** may show R3 dipping slightly deeper than R2; **`sscacc`** opens headway slightly on disturbances and closes very slowly (`0.01 s/s`), keeping R3's speed dip **smaller than or equal to R2's**. | Sustained accordion oscillation growing from R2 → R3. |
| **P9** | 3 rovers coaxial, `0.90 m` gaps | All 7 strategies complete `nominal`, `degraded`, and `blackout` cleanly with `0` contacts. **`event`** looks identical to `baseline` while cutting V2V packets ~45–50%; **`dmpc`** is typically the tightest/smoothest tracker. | Any loop overrun (`> 0.25 s`) on `dmpc` or gap `< 0.45 m`. |

