# PLATOON-X – Controller Code for the UGV Rovers

All the longitudinal controllers used in the PLATOON-X simulation work, packaged for the three UGV rovers (R1, R2, R3).

- **Language and dependencies:** pure Python 3. There are no third-party packages, and no PyChrono, LangGraph or LLM is needed.
- **Raspberry Pi:** the package runs as it is on the Pi.
- **Equivalence with the simulation:** the control maths is unchanged. `tests/test_equivalence.py` checks that every control law gives the same output as the original simulation code.

```
PLATOON-X_Rover_Controllers/
├── platoonx_ctrl/                 <- copy this folder onto each rover
│   ├── messages.py                V2V message (+UDP JSON), ego state, delay compensation
│   ├── cacc.py                    baseline constant-time-gap CACC (frozen M2 law)
│   ├── adaptive_gap.py            information-age adaptive time gap (thesis contribution)
│   ├── link_envelope.py           link reliability estimator (NORMAL/WARNING/CRITICAL) + envelope
│   ├── acc_fallback.py            CACC -> ACC on LiDAR: alpha-beta tracker, sensor ACC, switch
│   ├── strategies.py              6 controllers: baseline, event, dmpc, consensus, ftc, marl
│   ├── platoon_controller.py      FollowerController / LeaderController = full stack in one call
│   ├── rover_bridge.py            odometry -> x, v, a ; a_des -> PWM ; V2V receiver
│   ├── v2v_link.py                UDP V2V: send, leader relay, seq/epoch filter, seeded disturbance injector
│   ├── run_logger.py              fixed-column CSV + JSON metadata per run
│   ├── params.py                  SIM_HMMWV (validated) and ROVER (starting values); + ROVER_V3 / SIM_HMMWV_V3
│   ├── fallback_v3.py             (2026-11-30) refined CACC <-> ACC switching '+acc3' (port of fallback2.py)
│   ├── sscacc.py                  (2026-11-30) string-stable CACC, strategy "sscacc" (port of ss_cacc.py)
│   ├── stability.py               (2026-11-30) string-stability numbers in pure Python (h_min, lag limit)
│   └── marl_policy.json           learned time-gap table (trained on the HMMWV twin)
├── examples/p5_rover_loop_template.py   how it plugs into the P4 loop (runs with --dry-run)
├── tests/test_equivalence.py      ported code == original simulation code (11 checks)
├── tests/test_rover_closed_loop.py  3-rover offline run, all 6 strategies, normal + blackout
├── tests/test_v2v_link.py         loopback UDP relay, packet rejection, injector, logger (9 checks)
├── tests/test_equivalence_v3.py   (2026-11-30) fallback_v3 / sscacc / stability == simulation code (12 checks)
├── tests/test_rover_closed_loop_v3.py  ROVER_V3: 7 strategies x 5 scenarios incl. position / speed faults
├── tests/test_rover_evidence.py   the log analyser recovers known values from synthetic logs (8 checks)
├── rover_evidence.py              (2026-11-30) run logs -> safety-case evidence (tests T1-T8)
├── PLATOON-X_Rover_Test_Kit.md    (2026-11-30) hardware tests T0-T8, acceptance criteria, analysis commands
├── PLATOON-X_Rover_End_to_End_Plan.md   what is done, what to change, experiment ladder
└── original_sim_code/             untouched copies of the simulation files, for reference
```

## 1. Where each piece came from

| Rover file | Original simulation code | What it does |
|---|---|---|
| `cacc.py` | `src/cacc_controller.py` | a = k_p·e + k_d·Δv + k_ff·a_leader, with e = (x_pred − x − L) − (d0 + h·v) |
| `adaptive_gap.py` | supervisor loop in `chrono_six_adaptive.py` | h = clamp(H0 + KGAIN·(EMA age − S0), H0, HMAX); peak age > 0.25 s → HMAX; rate-limited |
| `messages.compensate` | `chrono_six_adaptive.compensate` | x_pred += v·age + ½·a·age² (delay compensation) |
| `link_envelope.py` | `link_envelope.py` | estimator bands (120/250 ms, hysteresis, 1 s dwell, 0.5 s blackout); speed cap; acceleration ceiling; feed-forward trust |
| `acc_fallback.py` | `acc_fallback.py` + fallback switch in `chrono_six_adaptive.py` | ACC on LiDAR when age > 0.5 s; back after < 0.25 s for 0.5 s; 0.5 s blended hand-back |
| `strategies.py` | `strategies_ext.py`, `strategy_adapter.py`, event rule in `chrono_multistrategy.py` | the six pluggable controllers behind one interface |
| `platoon_controller.py` | the per-step order in `chrono_six_adaptive.py` | runs all layers in the validated order |
| `rover_bridge.py` | new | rover units (ticks, PWM) |

**Changes made for the rovers (the laws themselves are unchanged):**
- The fixed 2 ms simulation step is replaced by the real loop `dt`.
- Actuator limits and speed limits are now parameters.
- The LiDAR reading is passed in directly instead of being produced by the virtual sensor.

## 2. Quick start

```bash
python tests/test_equivalence.py          # expect: EQUIVALENCE: ALL PASS (11/11)
python tests/test_rover_closed_loop.py    # expect: CLOSED-LOOP: ALL PASS
python tests/test_v2v_link.py             # expect: V2V LINK: ALL PASS
python examples/p5_rover_loop_template.py --dry-run --role R2
```

Minimal use inside the 10 Hz follower loop:

```python
import platoonx_ctrl as P
ctrl  = P.FollowerController(P.ROVER, strategy="baseline")   # or dmpc / consensus / ftc / marl / event
odo   = P.OdometryState(ticks_per_m=103.50, x0=-1.0)         # R2, start 1.0 m behind R1
drive = P.AccelToPWM()
rx    = P.ClockedReceiver()
...
odo.update(tel["odl"], tel["odr"], now)
out = ctrl.step(now, dt, P.EgoState(odo.x, odo.v, odo.a),
                rx.get(pred_id), rx.get(0), lidar_gap, lidar_valid, lidar_is_new)
pwm = drive.update(out.a_des, odo.v, dt)
pwm, state, reason = safe_decision(pwm, ...)                 # P4 safety keeps final authority
pwm_l, pwm_r = apply_yaw_hold(pwm, yaw_deg)                  # P4 heading-hold unchanged
```

`out` also gives you values to log: `mode` (CACC / ACC / BLEND), `h`, `band`, `pred_age`, `v_cap` and `limited_by`.

## 3. Parameters: simulation vs rover

The time-based values (information-age thresholds, time gaps, switching times) carry over unchanged. The distance, speed and acceleration values are scaled to the rovers. The `ROVER` values are **starting points**; confirm them on the bench.

| Parameter | SIM_HMMWV (validated) | ROVER (start) | Note |
|---|---|---|---|
| d0 standstill gap | 4.0 m | 0.90 m | 0.90 + 0.5 × 0.2 m/s = 1.00 m, the same target as P4 |
| vehicle length L | 4.6 m | 0 | positions in the clear-gap frame (see `messages.py`) |
| cruise speed | 20 m/s | 0.22 m/s | P4 ran at about 0.2 m/s |
| a_min / a_max | −4.0 / +3.0 m/s² | −0.60 / +0.30 m/s² | |
| k_p, k_d, k_ff | 0.4, 0.7, 1.0 | same | retune if the gap oscillates |
| h0, hmax, S0, KGAIN | 0.5 s, 1.2 s, 0.10 s, 7 | same | |
| bands | 120 / 250 ms, 0.5 s blackout | same | |
| fallback on / off / hold / blend | 0.50 / 0.25 / 0.50 / 0.50 s | same | |
| envelope A_MAX (N/W/C) | 3.0 / 1.0 / 0.5 m/s² | 0.30 / 0.15 / 0.08 m/s² | |
| speed-cap rate, follower headroom | 0.6 m/s², 1.0 m/s | 0.05 m/s², 0.05 m/s | |

## 4. Things to sort out on the hardware (important)

1. **The P4 safety rule blocks the ACC fallback.**
   - P4 latches STOP when V2V is older than 0.60 s, but the fallback takes over at 0.50 s, so it only gets 0.1 s before the STOP.
   - To test the fallback, change only that rule: when V2V is lost, keep going in ACC on the LiDAR while the LiDAR is valid, and STOP if the LiDAR is also stale or invalid.
   - Keep all other P4 rules: LiDAR stop at 0.35 m and caution at 0.65 m, ESP32 staleness, battery, E-stop and loop overrun.
2. **Clock synchronisation.**
   - Information age = receiver time − sender timestamp, which needs the three Pis on the same time source (chrony/NTP).
   - Without that, `ClockedReceiver.receive_age()` gives a receive-side age, which is a lower bound.
3. **PWM calibration.**
   - `AccelToPWM` defaults (263 PWM per m/s, deadband 10) come from a single R1 measurement (0.19 m/s at PWM 60).
   - Measure the steady speed at 4–5 fixed PWM values on each rover and fit the line.
4. **Event-triggered broadcasting.**
   - The simulation's `max_silence` of 0.5 s is too long with the fallback switch. The age never falls below 0.25 s, so the follower stays in ACC.
   - On the rovers use `max_silence ≤ 0.15 s`; the closed-loop test does this and still saves about 50% of messages.
5. **FTC.** Its `beta` and `leak` were tuned per 2 ms step. At 10 Hz start with `beta ≈ 0.3` and `leak ≈ 0.05`. It also needs a reasonably clean measured acceleration from odometry or the IMU.
6. **MARL.** `marl_policy.json` was learned on the HMMWV twin. Treat it as a heuristic on the rovers, or retrain it with rover runs (`original_sim_code/train_marl.py` shows the method).
7. **DMPC.** The grid search costs 61 × 8 rollouts per cycle, which is fine at 10 Hz on a Pi 4. Check the loop time stays below the P4 overrun limit of 0.25 s.

## 5. Test results (offline, this package)

- **`test_equivalence.py`: 11/11 PASS.** At the simulation's 2 ms step, the following match the original code exactly or to round-off:
  - the CACC law;
  - DMPC, consensus, FTC and MARL;
  - the estimator bands;
  - the envelope and speed cap;
  - the tracker and sensor ACC;
  - the fallback switch.

  The adaptive gap differs by at most 0.4 ms of h, because the 1 s peak window is now time-based instead of sample-based.
- **`test_rover_closed_loop.py`: 12/12 PASS.** This covers all six strategies, each with a normal link and with a 2.5 s blackout during a leader slow-down:
  - minimum clear gap ≥ 0.87 m, with no collision;
  - RMS gap error 0.009–0.026 m in CACC mode.

  This is a point-mass check of the software logic. It does not replace the floor tests.

## 6. Suggested order on the rovers (after P4)

1. **P5 – baseline CACC with a fixed gap.** Run `strategy="baseline"` with `use_adaptive_gap=False`, `use_envelope=False` and `use_fallback=False`. This is the constant-time-headway step planned after P4.
2. **P5b – add the adaptive gap and delay compensation.** Repeat P5 with an injected V2V delay (hold messages in software).
3. **P6 – add the link estimator and envelope.** Inject loss and reduced V2V rate.
4. **P7 – add the ACC fallback.** Change the safety rule first (Section 4.1), then use a short software V2V blackout.
5. **Then the other strategies:** dmpc, consensus, event, ftc, marl. Switch with one argument; everything else stays the same.

Keep the same ladder as P4 at every stage: wheels-clear first, then one follower, then three rovers.

## 7. Additions of 2026-11-30 (item 6: rover test kit)

The refined switching validated in Chrono (`+acc3`: confirm-before-switch, V2V/LiDAR cross-check, collision guard,
fresh agreement clock, LiDAR-corrected CACC on position faults) and the string-stable CACC `sscacc_u2` are now in the
package, together with a log analyser and a hardware test protocol. All of it is additive:

- `ROVER` still uses the original switch and every original test gives identical numbers.
- Use `P.ROVER_V3` to get the new switching.
- Use `strategy="sscacc"` for the string-stable law. In mode `u` every rover must broadcast its commanded
  acceleration; the loop template does this with `--strategy sscacc`.

See `PLATOON-X_Rover_Test_Kit.md` for:

- what each new file does;
- the rover starting values and why they were chosen;
- the offline results (equivalence 12/12, closed loop 35/35, analyser 8/8);
- tests T0–T8, which link the safety case's assumptions to measurements on the rovers.

## 8. Complete rover runtime and lab tooling (2026-11-30)

Everything needed to run the hardware week from the laptop: **read `LAB_RUNBOOK.md`** (setup, day-by-day plan, acceptance
criteria, troubleshooting, command reference).

| Path | What it is |
|---|---|
| `rover_main.py` + `rover_lab/` | the program on every Pi: ESP32 UART (T:1001 / T:11), LD19 LiDAR driver or the lab `LidarModule`, P4 safety rules ported 1:1 + plan C6 + operator heartbeat + battery start gate, UDP E-stop (same packet as `p4_estop_gui.py`), clock sync (chrony or software sync to R1), heading hold, leader / test profiles, the 10 Hz loop, simulated hardware |
| `hw_tests/` | T0 pre-flight, T3 link probe, T4b LiDAR calibration, T9 compute load |
| `laptop/` | `orchestrator.py` (SSH launch, START, heartbeat, E-stop, log collection, calibration), `lab_gui.py`, `campaigns.py` (C5, T0SAFE, T1, T2, T10, SMOKE, P5-P9, T5N, T6, T8 as data), `analyze_runs.py` (metrics, mean +- CI tables, PWM-map fit) |
| `sil/sil_platoon.py` | software-in-the-loop: the same runs with simulated rovers on real UDP |
| `tests/test_lab_units.py`, `tests/test_lab_sil.py` | 8/8 and 9/9 offline |
| `deploy/setup_chrony.sh` | optional chrony (R1 = server) |

Additive changes to `platoonx_ctrl` (every earlier test gives identical output): `PlatoonParams.use_delay_comp`
(default True), `V2VLink.send_state(extra=...)` / `latest_extra()` / `arrival_time()`, `DisturbanceInjector(delay_schedule=...)`,
eight appended `RunLogger` columns. `rover_evidence.py`: T2 onset at a PWM cut, T1 fit on the step phase of rover_lab logs.
