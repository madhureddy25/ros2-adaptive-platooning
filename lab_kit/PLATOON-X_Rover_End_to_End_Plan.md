# PLATOON-X — UGV Rover End-to-End Plan
### From the completed P4 distance platoon to the full thesis stack on three rovers · CB.EN.P2ATE25005

This plan covers:
- **Part A:** what is already done on the rovers;
- **Part B:** the target system;
- **Part C:** every change still needed outside the controller package, file by file, with code;
- **Part D:** the experiment ladder that reproduces the thesis results on hardware;
- **Part E:** the checklists.

The controllers themselves are in `platoonx_ctrl/` (see `README.md`).

Phase names follow the latest validation reports: P3 = safety, P4 = distance platoon. The matching IDs from the October `Hardware_Roadmap_FINAL.md` are shown in brackets.

---

## Part A — Where we are (completed and validated)

| Phase | What was done | Evidence |
|---|---|---|
| P0 baseline [P0] | R1→R2→R3 command relay, ESP32 serial, UDP V2V, CSV logger | `platoon_3ugv.py`, `HARDWARE_CALIBRATION_LOG.md` |
| Calibration [P2] | Odometry 104.00 / 103.50 / 103.03 ticks/m (R1/R2/R3); gyro-z bias −18.36 / −5.46 / +4.72 LSB; heading-hold Kp = 2.5 PWM/deg (±12 PWM); R1 steady 0.19 m/s at PWM 60 | P4 report §5.1, session log 10 Oct |
| LiDAR [P3] | STL-19P / LD19 forward cone 90.4° ± 15°, 10 Hz, ±1 mm stability; chosen over OAK-D stereo for gap control (stereo phantom jumps) | P3–P6 report (17 Oct) |
| Fault benchmarks [P6 part] | Stale-LiDAR detection 501.6 ms; real over-the-air V2V: 0 % loss, 9.9 Hz, ±7.8 ms jitter, timeout detected at 612 ms, re-acquisition 14 ms | Phase-1 fault report |
| Single-rover safety [P6/P7] | LiDAR auto-stop at 0.35 m → settled 0.322 m, overshoot 2.8 cm, 40 ms response | P3–P6 report |
| P3 safety stack | `SafetyGuard` NOMINAL→CAUTION→STOP with fault latch; live stale-LiDAR STOP in 465–504 ms (all 3 rovers); obstacle stop with 9.7 mm post-trigger travel (R2, R3); ESP32 hardware watchdog ≈ 3.0 s, so P4 adds a 0.25 s software telemetry timeout | P3 report (18–23 Nov) |
| P4 distance platoon [P9] | 10 Hz, `ESP32Link`, `safe_decision()` fail-closed, IMU heading-hold, start-up gates, UDP E-stop GUI; Stage 4: 3 rovers, 3.0 m, 0 UART errors, 0 overruns, 0 V2V timeouts, gap error −1.3 cm (R2) and +5.2 cm (R3) vs 1.00 m | P4 report (23 Nov) |
| Controllers | All six simulation controllers + adaptive gap + estimator/envelope + ACC fallback, packaged for the rovers. Tests: equivalence 11/11, closed loop 12/12, V2V link 9/9 | `PLATOON-X_Rover_Controllers/` |

**Not yet done on hardware:**
- constant-time headway and CACC;
- V2V delay compensation and adaptive gap;
- link estimator and envelope;
- ACC fallback;
- seeded degradation experiments;
- multi-strategy comparison;
- leader loss and election, and safe re-entry;
- AI advisory on the rovers;
- the final integrated demo.

---

## Part B — Target system on every rover (10 Hz)

```
 ESP32 T:1001 ──► OdometryState (x, v, a)   ◄── calibrated ticks/m      [rover_bridge.py]
 LiDAR cone   ──► gap, valid, timestamp                                  [existing LidarModule]
 UDP V2V      ──► V2VLink.poll(): newest pred/leader, relay leader,      [v2v_link.py]
                  reject old seq/epoch, (experiments) DisturbanceInjector
        │
        ▼
 FollowerController.step()  (leader: LeaderController.step())           [platoon_controller.py]
   info age → link band → adaptive h → strategy (6) → ACC fallback → envelope → a_des
        │
        ▼
 AccelToPWM.update(a_des, v) → desired PWM                              [rover_bridge.py]
        │
        ▼
 safe_decision(desired PWM, …) + SafetyGuard(latch)  ◄── FINAL AUTHORITY [existing P4, one rule changed]
        │
        ▼
 apply_yaw_hold(PWM, yaw) → T:11 L/R → ESP32   (ESP32 3 s watchdog below everything)
        │
        ▼
 V2VLink.send_state(own x, v, a)   ·   RunLogger.row(… every field …)   [v2v_link.py, run_logger.py]
```

**Authority, highest to lowest (unchanged from the roadmap):**
1. physical / GUI E-stop;
2. ESP32 watchdog;
3. software timeouts;
4. `SafetyGuard` / `safe_decision`;
5. platoon controller;
6. mission logic;
7. AI advisory (never in the motor path).

---

## Part C — What must change outside the controllers (file by file)

### C1. New main script `p5_cacc_platoon.py` (copy of `p4_distance_platoon.py`)

Keep these unchanged: `ESP32Link`, LiDAR reading, `safe_decision()` (except C6), `update_yaw_deg()`, `apply_yaw_hold()`, start-up gates, the E-stop listener, the battery and tilt checks, and the `test` offline mode.

Replace the following:

| P4 code | Replace with |
|---|---|
| `compute_gap()` + `follower_pwm()` | `FollowerController.step()` → `AccelToPWM.update()` |
| leader `LEADER_PWM` ramp | `LeaderController.step(v_target)` → `AccelToPWM` (a speed profile, not a fixed PWM) |
| P4 V2V packet (distance + PWM) | `V2VLink.send_state(V2VMessage(id, seq, t, x, v, a))` |
| P4 log dict | `RunLogger.row(...)` with the fixed columns in `run_logger.COLUMNS` |

New command-line arguments:
- `--strategy {baseline,event,dmpc,consensus,ftc,marl}`
- `--adaptive/--no-adaptive`, `--envelope/--no-envelope`, `--fallback/--no-fallback`
- `--inject-delay`, `--inject-jitter`, `--inject-loss`, `--inject-keep-every`, `--inject-blackout t0,dur`, `--seed`
- `--run-id`, so log files are named `p5_R2_<strategy>_<condition>_s<seed>`

Skeleton (follower):

```python
import platoonx_ctrl as P
params = P.ROVER  # or dataclasses.replace(P.ROVER, use_adaptive_gap=args.adaptive, ...)
odo   = P.OdometryState(ROVER_CPM[rid], x0=x0)          # x0 = x_pred0 - lidar_gap0 (clear-gap frame)
ctrl  = P.FollowerController(params, args.strategy)
drive = P.AccelToPWM(pwm_per_mps=PWM_PER_MPS[rid], pwm_deadband=PWM_DEADBAND[rid])
inj   = P.DisturbanceInjector(seed=args.seed, delay=args.inject_delay, ...) if args.inject else None
link  = P.V2VLink(my_id, 5000, downstream=[(SUCC_IP, 5000)], relay_ids={0}, injector=inj)
log   = P.RunLogger(f"logs/{run_id}", meta=dict(params=..., injector=inj.profile() if inj else None, git=...))

while running:                                           # 10 Hz, same timing/overrun check as P4
    now = clock()                                        # synchronised clock (C3)
    tel = esp.latest();  odo.update(tel["odl"], tel["odr"], now)
    link.poll(now)
    gap, valid, ts = lidar_forward()                     # from LidarModule.get_forward_gap_info()
    out = ctrl.step(now, DT, P.EgoState(odo.x, odo.v, odo.a),
                    link.latest(pred_id), link.latest(0), gap, valid, ts != last_ts)
    pwm_des = drive.update(out.a_des, odo.v, DT)
    pwm, state, reason = safe_decision(pwm_des, requested_state, guard, comm_age=out.pred_age, ...,
                                       acc_fallback_active=(out.mode != "CACC"))   # C6
    if state == "STOP": drive.reset(0.0)
    pl, pr = apply_yaw_hold(pwm, yaw)
    esp.send({"T": 11, "L": pl, "R": pr})
    link.send_state(P.V2VMessage(my_id, seq, now, odo.x, odo.v, odo.a)); seq += 1
    log.row(t=now, rover=rid, strategy=args.strategy, x=odo.x, v=odo.v, a=odo.a, mode=out.mode,
            h=out.h, band=out.band, pred_age=out.pred_age, a_des=out.a_des, pwm_desired=pwm_des,
            pwm_final=pwm, pwm_l=pl, pwm_r=pr, safety_state=state, safety_reason=reason, ...)
```

### C2. V2V packet and relay
- **Packet:** `{type:"STATE", sender_id, sequence_number, sim_time, x, velocity, acceleration, epoch, relay}`. `V2VMessage.to_bytes()` and `V2VLink` already build it.
- **Leader state to R3.** R3 needs the leader's state for feed-forward and leader-loss detection, and R2 must forward R1's packet without re-timestamping it. `V2VLink(relay_ids={0})` on R2 does this; the loopback test confirms R3 sees the original timestamp.
- **Packet hygiene:** packets with an old sequence number, an older topology epoch, non-finite values or bad JSON are rejected and counted in `link.stats`.

### C3. Clock synchronisation (required for information age)
- **Why:** information age = receiver clock − sender timestamp, so all three Pis need one time source.
- **Setup:** install `chrony`. Make R1, or the laptop, the server (`allow 172.17.80.0/24`, `local stratum 8`). On R2 and R3 add `server 172.17.80.170 iburst minpoll 2 maxpoll 4`.
- **Check:** `chronyc tracking` should show an offset below 2–3 ms. Log it in `clock_offset_ms` every run.
- **Fallback:** until chrony is verified, use `link.receive_age()` and mark the run as "receive-side age".
- **Time functions:** use `time.time()` for timestamps (synchronised wall clock), but `time.monotonic()` for loop timing.

### C4. State estimation
- **Position and speed:** `OdometryState` with the calibrated ticks/m. Speed is EMA-filtered (τ = 0.3 s); acceleration is EMA-filtered (τ = 0.5 s).
- **Acceleration:** optionally replace it with IMU `ax` after bias removal and scale calibration (LSB → m/s²). FTC relies on this signal.
- **Start-up frame:**
  - R1 x0 = 0.
  - R2 x0 = −gap₀(R1–R2), measured by R2's LiDAR.
  - R3 x0 = x0(R2) − gap₀(R2–R3).
  - Rovers must start coaxial, as in P4.

### C5. Actuation calibration (per rover)
- **PWM-to-speed table.** Drive at PWM 30 / 45 / 60 / 75 / 90 for 5 s each on the floor. Record steady speed from odometry and fit `v = (PWM − deadband) / k`. Store `PWM_PER_MPS[rid]` and `PWM_DEADBAND[rid]`; the current default is 263 / 10, from one R1 point only.
- **Braking test.** Cut PWM at 0.2 m/s and measure the stopping distance. This sets the realistic `a_min`: the session log gives about −0.4 m/s² under controlled deceleration, so −0.6 m/s² must still be checked.
- **PI tuning.** Tune the `AccelToPWM` PI (kp 120, ki 60) wheels-clear first, then on the floor: a step in v_ref should settle without overshoot above 10 %.
- **Slew limit.** Keep P4's `PWM_RAMP_UP` (15 per cycle) as an extra slew limit after `AccelToPWM`.

### C6. One SafetyGuard rule must change (to allow the ACC fallback)
P4 latches STOP when V2V is older than 0.60 s. The fallback takes over at 0.50 s, so it would never run. Change only this rule; keep every other P4 STOP:

```python
V2V_HARD_TIMEOUT = 3.0     # s: even in ACC, stop if V2V has been dark this long (operator decision)
def v2v_rule(comm_age, lidar_ok, fallback_enabled):
    if comm_age < COMM_TIMEOUT:               # 0.60 s, unchanged
        return None                           # V2V fine
    if fallback_enabled and lidar_ok and comm_age < V2V_HARD_TIMEOUT:
        return ("CAUTION", "V2V_LOST_ACC_FALLBACK")   # keep moving on LiDAR, logged
    return ("STOP", f"V2V_TIMEOUT ({comm_age:.3f}s)") # as before
```

**Unchanged:**
- LiDAR STOP at 0.35 m and CAUTION at 0.65 m;
- stale-LiDAR STOP (> 0.5 s);
- ESP32 staleness (> 0.25 s);
- estimated-gap emergency;
- battery;
- loop overrun;
- E-stop;
- the fault latch.

Before the floor, run P4's offline `test` mode extended with the new rule: V2V dark with LiDAR valid → CAUTION; V2V dark with LiDAR stale → STOP.

### C7. Experiment tooling
- **Disturbance injector.** Use `DisturbanceInjector` (receiver side, seeded) for delay, jitter, loss, Gilbert burst loss, rate reduction and blackout windows. Use the same seed list for every controller, and save the profile in `*_meta.json`.
- **Leader profiles.** Add a profile file for `LeaderController`:
  - `cruise`: ramp to 0.22 m/s and hold;
  - `dip`: 0.22 → 0.10 → 0.22 m/s, the disturbance used for string stability;
  - `brake`: 0.22 → 0 m/s;
  - `blackout-brake`: slow down inside a blackout.
- **Ground truth.** Lay tape marks every 0.5 m. Film each run from the side with a phone, with a tape measure in frame, to spot-check gaps against LiDAR.
- **Analysis.** Write `analyze_runs.py`, which reads all CSVs and reports for each run:
  - RMS spacing error;
  - minimum gap;
  - string-stability ratio (peak |v3 − v̄| / peak |v2 − v̄| during the dip);
  - jerk;
  - time in ACC;
  - V2V age statistics;
  - safety events.

  It should then aggregate mean ± CI per controller and condition.

### C8. Operator GUI (`p4_estop_gui.py`)
- **Add controls:** strategy selection, layer toggles, injector profile and seed, and the run ID. Send them to the rovers at start, or keep them as command-line arguments.
- **Add live readouts:** mode (CACC / ACC / BLEND), band, h, predecessor age and v_cap for each rover.
- **Keep** the 8× UDP E-stop burst exactly as it is.

### C9. Later phases: topology, re-entry, advisory
- **Leader loss and election:**
  - Leader-packet age > `LEADER_TIMEOUT` (0.8 s in `platoon_core`) → safe stop → lowest active ID becomes leader.
  - Increment `epoch`; `V2VLink` already rejects old epochs. Re-point predecessors.
  - Reuse the deterministic election logic in `original_sim_code/src_agents/topology.py` (pure Python: leader declared lost after three missed heartbeats, next surviving vehicle promoted). The epoch counter itself is new and handled by `V2VLink`.
- **Safe re-entry:** reuse `RejoinFSM` from `platoon_core.py` (HEALTH → COMM_SYNC → REAR_STAGING → SPEED_MATCH → GAP_VERIFY → ACTIVE) and the sim's `topology_rejoin.py` logic.
- **AI advisory (RAG + agents):**
  - Runs on the laptop, not in the 10 Hz loop.
  - It reads the logs and V2V stream and explains decisions.
  - It must never send motor commands. Keep the simulation invariant: executed plan = safety-approved plan.

---

## Part D — Experiment ladder on hardware (each stage = wheels-clear → 1 follower → 3 rovers)

| Stage [roadmap] | Configuration | Procedure | Acceptance (proposed) |
|---|---|---|---|
| **P5 CTH / CACC** [P10–P11] | `baseline`, adaptive/envelope/fallback **off**, h = 0.5 s, d0 = 0.9 m | cruise and dip profiles; compare against the P4 distance controller on the same profile | steady gap error < 5 cm; min gap > 0.35 m; no sustained oscillation; CACC peak gap error < P4's |
| **P5b network baseline** [P12 pre] | no control | 60 s of V2V at 10 Hz on each link; chrony offset | record native age, jitter and loss (reference for injection) |
| **P6 delay comp + adaptive h** [P12–P13] | 2×2: {fixed h, adaptive h} × {no compensation, compensation}; injected 100 ms delay at 10 Hz, 5 % loss; then 200 ms delay and keep-every 2/5 | dip profile, 5 seeds per cell, same seeds in every cell | adaptive + compensation has the lowest RMS gap error and the largest min gap in every condition (the thesis 2×2 result, on hardware) |
| **P7 estimator + envelope** [P13] | add the envelope; profiles that move the link NORMAL → WARNING → CRITICAL → NORMAL | log band, v_cap, limited_by | band changes match injected age (no chatter); speed cap only in CRITICAL; braking never limited |
| **P8 ACC fallback** [P14 part] | C6 rule in place; blackout 1.5 / 2.5 s; leader slows inside the blackout | with fallback vs without (without → STOP latch) | 0 contacts; switch at > 0.5 s age; blended hand-back; min gap > 0.35 m |
| **P9 six controllers** [P20] | `--strategy` × {nominal, degraded, blackout} × 5 seeds | identical profiles | table like thesis Fig. 5.10: RMS error, min gap, string ratio, messages saved (`event`) |
| **P10 faults and topology** [P14–P17] | leader loss (R1 stops broadcasting), follower dropout, re-entry at the rear | election + epoch; RejoinFSM | reconfiguration time measured; no unsafe gap; no thrashing on short dropouts |
| **P11 final demo** [P23] | full stack with ≥ 1 comms fault, ≥ 1 sensor degradation, ≥ 1 topology event | recorded video + logs | safety hierarchy preserved throughout; all logs reproducible |

**Statistics [roadmap P22].**
- Run 5 seeds per cell to start, and 10 if variance is high.
- Report mean ± 95 % CI and collision / near-miss counts.
- Keep tuning runs separate from evaluation runs.
- Never change gains between controller arms of the same comparison.

---

## Part E — Checklists

### E1. Per-rover configuration (one `rover_config.py`, version-controlled)

| | R1 | R2 | R3 |
|---|---|---|---|
| IP | 172.17.80.170 | 172.17.80.126 | 172.17.80.171 |
| ticks/m | 104.00 | 103.50 | 103.03 |
| gyro-z bias (LSB) | −18.3574 | −5.4588 | +4.7229 |
| PWM_PER_MPS / deadband | **calibrate (C5)** | **calibrate** | **calibrate** |
| a_min (braking test) | **measure** | **measure** | **measure** |
| LiDAR cone / offset | 90.4° ± 15° | 90.4° ± 15° | 90.4° ± 15° |
| battery cutoff | restore 3S cutoff ≈ 9.6–10.2 V (P4 temporarily 8.0 V) | same | same — **charge R3 first** (ended P4 at 9.89 V) |

### E2. Before every floor run
- chrony offset < 3 ms on R2 and R3;
- all batteries above the cutoff;
- `python tests/*.py` pass on each Pi;
- P4 `test` mode passes, including the new C6 cases;
- E-stop GUI armed;
- rovers coaxial at the start gap;
- clear 4 m lane with tape marks;
- logging directory empty for the new run ID.

### E3. Do not change
- ESP32 watchdog and the 0.25 s telemetry timeout;
- LiDAR STOP / CAUTION thresholds;
- the fault latch;
- the E-stop path;
- heading-hold;
- the controller laws, once a comparison has started.

AI stays off the motor path.

### E4. Known limits to state in the thesis or paper
- **Very low speeds:** 0.2 m/s and gaps of about 1 m, so dynamic effects are small. String-stability results are qualitative at this scale.
- **Odometry drift:** grows over distance. LiDAR is the trustworthy gap measurement and stays the safety check.
- **Straight runs only:** the LiDAR cone is ±15° until turning is characterised.
- **Wi-Fi conditions:** depend on the room. Always report the native network profile (P5b) next to the injected one.
- **MARL table:** trained on the HMMWV twin. On the rovers it is a heuristic unless it is retrained.

---

## Part F — EVERYTHING in the digital twin → what it becomes on the rovers

This part covers every module and scenario built in the digital twin, not only the controllers.

Status column:
- **PORTED**: in `platoonx_ctrl/` and tested.
- **REUSE**: pure Python; copy it and change only the parameters or the interface.
- **ADAPT**: logic reused, but a new input or output adapter is needed.
- **NEW**: has to be written for hardware.
- **NOT NEEDED**: replaced by the real rovers.

### F1. Core modules (M1–M10)

| Twin module | Twin files | What it did in simulation | On the rovers | Status | Stage |
|---|---|---|---|---|---|
| M1 vehicle dynamics + lift model | `src/dynamics.py` | point-mass physics; lift = wheels spin, body stops | real rover physics. The lift signature is kept as the detection rule (F2) | NOT NEEDED (signature reused) | — |
| M2 V2V network | `src/v2v_network.py`, `jitter_channel.py` | delay, loss, zero-order hold, jitter | real Wi-Fi UDP + `V2VLink` + seeded `DisturbanceInjector` | PORTED | P5–P9 |
| M2 CACC (frozen) | `src/cacc_controller.py` | baseline CTG law | `cacc.py` | PORTED | P5 |
| Adaptive gap + delay compensation | `chrono_six_adaptive.py` | thesis contribution (2×2: 47.7–69.0 % lower error) | `adaptive_gap.py`, `messages.compensate` | PORTED | P6 |
| Link estimator + envelope | `link_envelope.py` | NORMAL / WARNING / CRITICAL, speed cap, acceleration ceiling | `link_envelope.py` | PORTED | P7 |
| ACC fallback (α-β LiDAR) | `acc_fallback.py`, `range_sensor.py` | removed blackout collisions (2,040 runs) | `acc_fallback.py` with the real LiDAR (`force_acc` for fault-ordered ACC) | PORTED | P8 |
| Six pluggable controllers | `strategies_ext.py`, `strategy_adapter.py`, `chrono_multistrategy.py`, `train_marl.py` | 750-run benchmark | `strategies.py` (+ `EventTrigger`) | PORTED (MARL table needs retraining) | P9 |
| M3 RAG knowledge base | `src/rag/`, `vector_store*/`, `build_focused_kb.py`, `rag_advisor.py` | retrieved evidence for decisions | runs on the **laptop**, which reads rover logs / UDP telemetry; never on a Pi motor loop | ADAPT (telemetry → query adapter) | P13 |
| M4 deterministic fault supervisor | `src/agents/supervisor.py` (LangGraph) | lift fault: slip ≥ 0.9 and body motion ≤ 1 mm → EMERGENCY_STOP(lifted) + SWITCH_CACC_TO_ACC(follower) | `fault_monitor.py` on each Pi with the same thresholds and rover inputs (F2). The decision is applied through `safe_decision` (STOP) and `FollowerController.step(force_acc=True)` | ADAPT | P10 |
| M5.3a topology / election | `src/agents/topology.py` | 3 missed heartbeats → next vehicle promoted | `topology_node.py`: heartbeat = V2V STATE packet. The promoted rover swaps `FollowerController` → `LeaderController`; `epoch += 1` (V2VLink rejects old epochs) | ADAPT (election logic reused as is) | P11 |
| Rejoin supervisor | `topology_rejoin.py`, `platoon_core.RejoinFSM` | old leader rejoins at the tail | same FSM: HEALTH → COMM_SYNC → REAR_STAGING → SPEED_MATCH → GAP_VERIFY → ACTIVE | REUSE | P11 |
| M5.1 reporter, M5.3b CrewAI advisors, tracing | `src/agents/reporter.py`, `crew.py`, `agent_trace.py` | explain-only text, LangSmith traces | laptop "advisory station": explains the logged rover decisions, writes agent traces per run; **advisory only** | REUSE (laptop) | P13 |
| M6 metrics | `src/metrics.py`, `compare_all.py`, `parse_suite.py` | RMS spacing error, string stability, jerk, TTC | `analyze_runs.py` reads `RunLogger` CSVs, reusing the same metric definitions | ADAPT | every stage |
| M10 autonomy layer | `autonomy_layer.py` (SafetyArbiter), `rule_reasoner.py`, `chrono_autonomy_scenario.py`, `montecarlo_autonomy.py` | road events (stop sign, speed zone, stopped obstacle): scripted vs rule-aware; arbiter keeps the floor | leader-only: events placed at odometry positions on the floor (tape) and the stopped obstacle is a real box seen by LiDAR. `RuleReasoner` → behavior → `LeaderController` target speed; `SafetyArbiter` limits scaled to rover size | REUSE (rover parameters) | P12 |
| Live-LLM behaviour arm | `llm_behavior_adapter.py`, `platoonx_behavior_hook.py`, `smoke_test_live_llm.py` | bounded LLM proposes a behaviour; the arbiter decides | laptop only, at the leader's decision points, over UDP with a timeout. If there is no answer in time the deterministic choice is used | ADAPT (optional) | P13 |
| Dashboard | `chrono_dashboard.py`, `live_telemetry.py` | browser command centre that tails a live CSV | laptop collects rover UDP telemetry into the same live-CSV format; the dashboard is reused | ADAPT | P5 onward |
| Rare-event analysis | `rare_event_analysis.py`, `importance_sampling.py`, `worst_case_gap_bound.py` | EVT bound ≈ 3 × 10⁻⁶; 0 / 2,000 IS runs; 3.9 m kinematic floor | **worst-case gap bound recomputed with rover parameters** (deterministic, needs measured a_min and reaction time). EVT and IS stay simulation evidence, because hardware run counts are too small | REUSE (bound only) | P8 |
| Monte-Carlo campaigns | `montecarlo_*.py`, `chrono8_montecarlo.py`, `run_suite.py` | thousands of seeded runs | hardware: 5–10 seeded runs per cell with the same injector seeds; the simulation campaigns remain the statistical backbone | ADAPT | P6–P9 |
| Blender export | `chrono_blender_export.py`, `blender_export/` | visualisation | — | NOT NEEDED | — |

### F2. Every simulation scenario → rover experiment

| Twin scenario | What happens | Rover version (how to stage it safely) | Needs |
|---|---|---|---|
| CHRONO-4/5/6/7 cruise + disturbance, fixed vs adaptive | leader speed dip under a degraded link | **P5–P6:** `dip` leader profile + injector (100 / 200 ms, keep-every, loss) | package + C1–C7 |
| Scenario A: degradation sweep | link gets steadily worse during the run | **P7:** injector ramp (delay 0 → 300 ms over 30 s); watch band and h rise | injector ramp option (small addition) |
| Blackout + hard brake (envelope study, 2,040 runs) | V2V dark while the leader brakes | **P8:** `inject-blackout 24,2.5` with leader `blackout-brake` profile; with vs without fallback | C6 safety rule |
| CHRONO-9A lift fault | follower lifted: wheels spin, body stops | **P10:** lift R2 by hand on a stand while running (wheels free). Detect wheel speed > 0.1 m/s with LiDAR gap rate ≈ v_pred (body not moving) or the tilt guard for > 0.5 s → STOP R2 (latched), R3 `force_acc=True` and stop behind | `fault_monitor.py` |
| CHRONO-9B leader dropout + election | leader stops sending heartbeats | **P11:** R1 stops broadcasting (`--drop-at 15`) and stops. R2 declares leader lost, is promoted, epoch + 1, and R3 retargets | `topology_node.py` |
| CHRONO-9D old leader rejoins at tail | R1 comes back | **P11:** R1 restarts in REJOIN mode behind R3 (RejoinFSM) | rejoin wiring |
| Scenario B: cascading leader loss | R1 lost, then the new leader R2 lost | **P11:** R1 then R2 stop broadcasting, 10 s apart; R3 alone stops safely or becomes leader | `topology_node.py` |
| Scenario C: flapping comms | brief glitches (< 3 beats) must **not** trigger election | **P11:** injector blackouts of 0.1 s every 4 s; check zero elections and no thrashing | injector + `topology_node.py` |
| CHRONO-11 combined | M2 + M3 + M4 + M5 + rejoin in one run | **P14:** one scripted 3-rover run chaining degradation → leader loss → rejoin → lift fault, with the advisory station explaining | all of the above |
| CHRONO-12A rear join with admission handshake | candidate asks to join; leader admits by capacity, gap, relative speed and comms band | **P12:** R3 starts 2 m behind, sends JOIN_REQUEST; leader admits; handshake (REQUEST → ASSESS → RESPONSE → CONFIRM → ACK); R3 engages CACC at the admitted h | `join_protocol.py` (new message types on `V2VLink`) |
| CHRONO-12B join in middle | candidate in the adjacent lane inserts between two members (R3 opens a gap to h = 1.6 s) | **P12 (advanced):** two taped lanes; R2 runs alongside; R3 opens the gap; R2 makes a slow lateral S-move with yaw-rate primitives. Do only after straight-line work is solid | lateral manoeuvre primitive |
| 12A / 12B traffic variants | other traffic around the platoon | optional: a manually driven 4th object (or rover) as traffic; the LiDAR cone handles it as an obstacle | — |
| EMV preemption | ambulance from behind: beacon (or sensor) → platoon yields to the shoulder and re-forms | **P12 (advanced):** no 4th rover, so a **virtual EMV**: the laptop broadcasts sender 99 with a simulated x, v approaching from behind. Platoon yields (slow lateral offset of about 0.3 m, then slow), "lets it pass", and re-forms. Sensor fallback: LD19 is 360°, so a rear sector can detect a person-pushed object | `emv_mode.py` + lateral primitive |
| M10 autonomy (stop sign, speed zone, obstacle) | leader handles road events; scripted vs rule-aware | **P12:** events at odometry marks (stop line at 1.5 m, speed zone 2–3 m at 0.12 m/s, box at 3.5 m). Compare scripted vs rule-aware leader, same safety arbiter | `autonomy_layer.py` / `rule_reasoner.py` with rover parameters |
| Six-controller Monte-Carlo | 6 × 5 conditions × 25 seeds | **P9:** 6 × 3 conditions × 5 seeds on hardware | package |
| Rare-event / worst-case bound | statistical and deterministic safety evidence | **P8:** recompute `worst_case_gap_bound.py` with rover a_min, reaction time and speed; check every hardware blackout run stays above it | measured a_min |

### F3. New code still to write (beyond the controller package)

| File | Purpose | Based on | Effort |
|---|---|---|---|
| `p5_cacc_platoon.py` | main 10 Hz loop (Part C1) | `p4_distance_platoon.py` + `examples/p5_rover_loop_template.py` | M |
| `safe_decision` patch | V2V-lost → ACC while LiDAR valid (C6) | P4 code | S |
| `rover_config.py` | per-rover constants (E1) | P3/P4 reports | S |
| `calibrate_pwm.py` | PWM → speed table, braking test (C5) | P2 scripts | S |
| `analyze_runs.py` | metrics + aggregation (C7) | `src/metrics.py`, `compare_all.py` | M |
| `fault_monitor.py` | lift-fault and other M4 rules on rover inputs | `src/agents/supervisor.py` thresholds | M |
| `topology_node.py` | heartbeat, election, epoch, promotion, rejoin wiring | `src/agents/topology.py`, `topology_rejoin.py`, `RejoinFSM` | M–L |
| `join_protocol.py` | 12A/12B handshake + admission | `chrono_twelve_a_join.py`, `chrono_twelve_b_joinmid.py` | M |
| `leader_events.py` | M10 events at odometry marks + RuleReasoner/SafetyArbiter at rover scale | `autonomy_layer.py`, `rule_reasoner.py` | M |
| `emv_mode.py` + lateral primitive | virtual EMV beacon, yield, re-form | `chrono_emv_preempt.py` | L |
| `advisory_station.py` (laptop) | live telemetry → RAG + CrewAI explanations + dashboard feed | `rag_advisor.py`, `crew.py`, `chrono_dashboard.py`, `live_telemetry.py` | M |

### F4. Full stage list (Part D extended)

| Stage | Content | Depends on |
|---|---|---|
| P5 | CTH / CACC baseline + network baseline + clock sync | C1–C5 |
| P6 | delay compensation + adaptive gap (2×2 on hardware) | P5, injector |
| P7 | link estimator + envelope, Scenario A sweep | P6 |
| P8 | ACC fallback, blackout + brake, rover worst-case bound | C6, P7 |
| P9 | six controllers comparison | P5–P8 |
| P10 | lift fault (9A) via `fault_monitor` | P8 (`force_acc`) |
| P11 | leader loss / election (9B), rejoin (9D), cascade (B), flapping (C) | `topology_node` |
| P12 | rear join (12A); optional mid-join (12B), M10 road events, virtual EMV | `join_protocol`, `leader_events`, `emv_mode` |
| P13 | advisory station (RAG + agents + dashboard), live-LLM arm optional | logs from P5+ |
| P14 | combined run (CHRONO-11 on hardware) + final demo [roadmap P23] | all |

**Rule for every stage:** wheels-clear → 1 follower → 3 rovers. Deterministic safety always decides; AI only explains.
