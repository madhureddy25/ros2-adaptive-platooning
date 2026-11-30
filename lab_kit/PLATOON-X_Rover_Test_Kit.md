# PLATOON-X — Rover Test Kit
### Hardware evidence for the safety case · item 6 · 2026-11-30

The safety case (`../PLATOON-X_Safety_Case.md`) rests on a few assumptions that only the rovers can confirm: how fast each rover responds to an acceleration command, how hard it can brake, what the real link and LiDAR look like, and whether the switching rules behave on hardware as they did in simulation. This kit provides:

- the controller additions the tests need (refined switching `+acc3`, the string-stable CACC `sscacc_u2`, string-stability numbers in pure Python);
- tests T0–T8, each with a procedure and an acceptance criterion tied to a safety-case assumption;
- `rover_evidence.py`, which turns the run logs into PASS / FAIL / INFO lines and a JSON evidence record;
- offline tests that check all of the above without hardware.

Everything is additive. `ROVER` (the default parameter set) still runs the original switching, and the original tests give identical results.

---

## 1. What was added to `platoonx_ctrl`

| File | What it is | Ported from |
|---|---|---|
| `fallback_v3.py` | `FallbackV3`, the refined CACC ↔ ACC switching (`+acc3`): U1 hand-back at 0.40 s, U2 V2V/LiDAR cross-check, U3 confirm-before-switch, U6 collision guard, R1 fresh agreement clock, R2 LiDAR-corrected CACC on position faults. `FallbackConfig.sim()` holds the simulation values exactly; `FallbackConfig.rover()` holds rover starting values. | `fallback2.py` |
| `sscacc.py` | `SSCACC`, the string-stable CACC (strategy `sscacc`). `SSCACCConfig.rover()` is `sscacc_u2` at rover scale: commanded-acceleration feed-forward (mode `u`); the gap opens at 0.2 s/s and closes at 0.01 s/s. | `ss_cacc.py` |
| `stability.py` | `h_min_ss`, `h_min_acc`, `tau_max_acc`: the string-stability numbers, without numpy | `string_stability.py` |
| `params.py` | `ROVER_V3` and `SIM_HMMWV_V3` (the recommended configuration); new fields `fallback_version` (default `"v1"`), `fallback_cfg`, `ss_cfg` | — |
| `platoon_controller.py` | `fallback_version="v3"` uses `FallbackV3`. R2 shifts the predecessor message before the law runs, as in `chrono_six_adaptive.py`. New outputs `flags` (`+corr` / `+guard`) and `bias`. | — |
| `run_logger.py` | three columns appended: `fb_flags`, `fb_bias`, `a_tx` | — |
| `examples/p5_rover_loop_template.py` | `--config rover_v3`, `--strategy sscacc` (every rover then broadcasts its commanded acceleration), `--fault pos|vel` (test T8, sender side, R1 only) | — |

Use:

```python
import platoonx_ctrl as P
ctrl = P.FollowerController(P.ROVER_V3, strategy="sscacc")      # or "baseline", "dmpc", ...
out = ctrl.step(now, dt, ego, pred_msg, lead_msg, lidar_gap, lidar_valid, lidar_new)
# out.mode CACC / ACC / BLEND, out.flags "+corr" / "+guard", out.bias (m)
```

**Rover starting values** (`FallbackConfig.rover()`; the time values are unchanged from simulation; confirm the rest with T4–T8):

| Value | Simulation | Rover start | Why |
|---|---|---|---|
| cross-check gap tolerance | 1.5 m + 5 % | 0.25 m + 5 % | covers odometry drift of the V2V positions and the 1 cm LiDAR noise (check with T4) |
| cross-check speed tolerance | 1.5 m/s | 0.10 m/s | about 45 % of the 0.22 m/s cruise speed |
| "closing" threshold | 0.5 m/s | 0.05 m/s | |
| guard: no-acceleration gap / margin | 3.0 m / 1.0 m | 0.65 m / 0.35 m | the P4 LiDAR CAUTION / STOP distances |
| guard decelerations | 0.3 / 0.5 / 4.0 m/s² | 0.045 / 0.075 / 0.6 m/s² | scaled by 0.15 (= −0.6 / −4.0) |
| ACC time-gap floor | 1.0 s | 1.0 s | string stable for lags up to 0.49 s (check with T1) |

The P4 `SafetyGuard` stays the final authority. Plan section C6 (one V2V rule changed so the ACC fallback can run) is still required.

---

## 2. Offline checks (no hardware; run on every Pi before floor tests)

```bash
python tests/test_equivalence.py          # 11/11  (unchanged)
python tests/test_rover_closed_loop.py    # 12/12  (unchanged)
python tests/test_v2v_link.py             # ALL PASS
python tests/test_equivalence_v3.py       # 12/12  new code == simulation code
python tests/test_rover_closed_loop_v3.py # 35/35  7 strategies x 5 scenarios with ROVER_V3
python tests/test_rover_evidence.py       # 8/8    the analyser recovers known values
```

Results in the sandbox (2026-11-30):

- **The original path is unchanged.** All 24 closed-loop cases (6 strategies × normal/blackout × 2 seeds) give results identical to the package before this change.
- **Equivalence, 12/12.**
  - `FallbackV3` matches `fallback2.FallbackV3`, and `FallbackV3(fresh_clock=False, pos_correct=False)` matches `FallbackV2`. Over 3 × 60 000 random steps (blackouts, bursts, slow links, position and speed faults), there are 0 mode or state mismatches and the maximum acceleration difference is 0.
  - `guard_limit` is identical on 200 000 random tracks.
  - `SSCACC` is identical in 5 configurations (modes a/u, `hdot_open` none/0.2, at 2 ms and at 10 Hz).
  - `stability.py` matches `string_stability.py` to within 7e-16. Examples: h_min of sscacc mode a at τ 0.41 s = 0.8345 s; ACC h_min at τ 0.41 s = 0.913 s; ACC with h = 1.0 s is string stable up to τ = 0.4928 s.
- **Closed loop at rover scale, 35/35.** There is no collision and the clear gap stays above 0.35 m in every case. The specific checks:
  - the blackout puts the followers in ACC;
  - the position fault turns on the corrected CACC (`+corr`);
  - the speed fault trips the cross-check;
  - normal runs raise no false cross-check alarm.
  - Under the position fault (R1 broadcasts 0.5 m too far ahead), the minimum gap is 0.892 m with `ROVER_V3` against **0.442 m with the original switch** (baseline law), and 0.895 m against 0.518 m for sscacc.
- **Analyser, 8/8, on synthetic logs with known truth.** The synthetic plant has lag 0.25 s, dead time 0.1 s, gain 0.9, 1 cm odometry ticks and 1 cm LiDAR noise.
  - T1 recovers 0.25 s / 0.10 s / 0.899 (R² 0.98).
  - T2 detects a follower that brakes weaker than its leader (ratio 1.25).
  - T3 finds the one injected outage (2.6 s of silence for a 2.5 s blackout at 10 Hz) and 4.7 % loss outside it (5 % injected).
  - T4: LiDAR minus odometry has bias 0.000 m and p99.9 of 0.035 m, against a 0.30 m tolerance.
  - T5: the blackout switch is by age, 0.4 s after the age passed 0.5 s; hand-back comes 0.5 s after fresh data.
  - T6 flags the frozen CACC at h = 0.5 s with 0.35 s of lag + dead time (R2/R1 peak ratio 1.40) and passes sscacc mode u (0.85).
  - T7: the minimum gap is 0.875 m.

These checks test software logic and the analyser. They are not floor tests.

---

## 3. Tests on the rovers

Each stage keeps the plan's ladder: wheels-clear first, then one follower, then three rovers (Part D of `PLATOON-X_Rover_End_to_End_Plan.md`). Logs use `RunLogger`, named `<test>_<condition>_s<seed>_<R1|R2|R3>.csv` so that `--run <base>` finds the three files.

| Test | Safety-case assumption | Procedure | Analysis | Acceptance |
|---|---|---|---|---|
| **T0 pre-flight** | — | Plan checklist E2: chrony < 3 ms, batteries, all offline tests pass on each Pi, E-stop armed, C6 rule in place and tested offline | — | all green |
| **T1 actuator lag** (each rover) | **A1** lag ≤ 0.49 s, so ACC with h = 1.0 s is string stable; sets `ss_cfg.tau` for mode a | Single rover on the floor. Script `a_des` as random steps of ±0.06 / ±0.12 m/s² held for 1 s, keeping the speed between 0.12 and 0.30 m/s. Collect **≥ 120 s**, for example 8 runs of 15 s in the 4 m lane. | `python rover_evidence.py lag logs/t1_*_R2.csv` (joint fit over all runs of one rover) | τ + dead time ≤ 0.49 s and position-fit R² > 0.9; record τ, dead time and gain |
| **T2 braking** (each rover) | **A2** a follower brakes at least as hard as its predecessor (the twin's worst cases need this, section 5 of the safety case) | Cruise at 0.2 m/s, then command `a_min` (−0.6 m/s²) to standstill; 5 repeats per rover (C5 braking test) | `python rover_evidence.py brake logs/t2_*.csv` | ratio predecessor / follower ≤ 1, or the stopping-distance deficit is smaller than the gap margin above 0.35 m; record the effective deceleration per rover |
| **T3 native link** | **A4** the hazard model covers the real link (outage lengths, loss) | No control. 60 s per link (R1→R2, R2→R3) plus a 10-minute soak, in the test room | `python rover_evidence.py comm logs/t3_*` | INFO, with numbers kept: age p50/p95/p99/max, loss inside and outside outages, outage count and lengths. **FAIL if any outage is longer than 12 s** (outside the hazard model's support). |
| **T4 sensor** | **A3** LiDAR and odometry agree well enough that the cross-check has no false alarms | P5 baseline platoon at cruise, 3 runs of 30 s | `python rover_evidence.py sensor --run logs/t4_cruise_s1` | LiDAR valid ≥ 98 %; p99.9 of \|LiDAR − odometry gap\| < half the cross-check tolerance (otherwise raise `xc_gap` or fix the start frame / ticks per metre) |
| **T5 switching** | **A5** the switching acts in time and only when it should | `ROVER_V3`, `DisturbanceInjector` blackouts of 1.5 s and 2.5 s with the leader slowing inside them (5 seeds each), plus 5 nominal runs | `python rover_evidence.py switch logs/t5_bo25_s1_R2.csv` and `... --nominal` for the nominal runs | switch by age while age ≤ 1.0 s + 1 cycle; hand-back ≤ 1.5 s + 2 cycles after the age is below 0.40 s; **no cross-check switch in nominal runs** |
| **T6 string stability** | **A6** the string-stable law does not amplify on the rovers | Dip profile (0.22 → 0.10 → 0.22 m/s), no other event in the 12 s after the dip; `sscacc` (mode u) and `baseline`, 5 seeds each | `python rover_evidence.py string --run logs/t6_ss_s1` | sscacc: peak and L2 speed-deviation ratios ≤ 1.10 (qualitative at 0.2 m/s); baseline reported for comparison |
| **T7 gap safety** | **A7** no unplanned contact or STOP | All runs above | `python rover_evidence.py safety logs/*.csv` | LiDAR clear gap > 0.35 m in every run; every STOP explained by an injected fault or the operator |
| **T8 data faults** | **A8** R2 (position fault) and U2 (speed fault) work on hardware | `ROVER_V3`. R1 runs `--fault pos` (0.5 m, 20–35 s) or `--fault vel` (0.15 m/s, 20–30 s); 3 seeds each | `python rover_evidence.py switch logs/t8_pos_s1_R2.csv`, then look at `corr_cycles` | pos: `+corr` engages and the gap does not drop by the fault size; vel: a cross-check switch to ACC |

`python rover_evidence.py all --run <base> --json evidence/<base>.json` runs every analysis the files allow and writes the record that goes into the safety case.

---

## 4. How the results feed the safety case

| Assumption | Used where | Measured by | If it fails |
|---|---|---|---|
| A1 lag ≤ 0.49 s | ACC 1.0 s string stability; sscacc mode a floor | T1 | raise `acc_h0` to the reported `acc_h_min_s`; use sscacc mode u |
| A2 follower brakes ≥ predecessor | worst cases of the twin search are leader-out-brakes-follower | T2 | larger d0 / h for that pair (the deficit is printed), or swap the rover order |
| A3 LiDAR ≈ odometry | no false cross-check alarms; R2 bias estimate | T4 | widen `xc_gap`, recalibrate ticks per metre |
| A4 hazard model covers the link | rare-event study (twin) | T3 | refit the nominal blackout model (`rare_event_twin.py summary --muL ...` re-weights without new runs; widen the support if an outage exceeds 12 s) |
| A5 switching timing | fallback rules U1–U3, R1 | T5 | check loop timing / clock sync first; the rules themselves are tested offline |
| A6 string stability on hardware | Theorem 3 holds for the rovers | T6 | identify the plant (T1); check that every rover broadcasts its commanded acceleration (mode u) |
| A7 no unplanned contact | top claim | T7 | stop the ladder; analyse the log |
| A8 data-fault handling | U2 / R2 | T8 | widen or narrow the tolerances with the T4 numbers |

**Limits to state.**
- **Rover scale.** The rovers run at 0.2 m/s with 1 m gaps, so string stability is qualitative.
- **Small sample.** Hardware runs show that the assumptions hold on these rovers. They do not estimate a 1e-6 probability: that comes from the twin (safety case section 4), conditional on the assumptions above.
