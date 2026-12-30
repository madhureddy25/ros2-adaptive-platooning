# PLATOON-X recovery playbook — fault signatures → recovery

Version 1.0 (2026-11-30). Generated from `platoon_harness/recovery_playbook.json` by `python -m platoon_harness.playbook --markdown` (edit the JSON, not this file).

Targeted recovery knowledge keyed to measurable fault signatures. Replaces the generic RAG corpus as the advisory context of the agent harness (Track B found that the generic corpus lowered diagnostic accuracy, 0.59 vs 0.66). Every entry is advisory: the deterministic M4/M5 supervisors and the vehicle-level fallback keep final authority.

## Why a targeted playbook

Track B (40 seeds, Nemotron 3.5 Lightning) measured the advisory model with and without the generic RAG corpus: diagnostic accuracy 0.66 without it, 0.59 with it. The code shows why the corpus could not help: the retrieval query is `recovery procedure for <mode> communication condition in platooning`, so it depends on the comms mode only. Over the 18 Track-B2 incidents (11 different fault categories) it produces 3 distinct queries — a lift fault, an approaching ambulance, a lost leader and a nominal run all receive the same chunks — and the chunks are generic engineering text, not this project's recovery rules or results.

The playbook is keyed to the fault instead: each entry has a signature (conditions on measured signals), and the entries whose signatures match the incident are what the model receives.

## How it is used (all advisory; the deterministic supervisors and the vehicle-level fallback decide)

* **Model context (Track-B2 variant H3):** the top 3 matched entries go into the prompt instead of RAG chunks (`HARNESS_RETRIEVAL=playbook` for the runtime).
* **Model context v2 (variant H4, added after the Nemotron run below):** the same entries without the nominal catch-all next to a fault match, with every condition marked [met] / [NOT met] and the rank stated (`HARNESS_RETRIEVAL=playbook_v2` for the runtime). H3 is kept unchanged so its result reproduces.
* **Deterministic baseline (variant P):** the top full match is the recommendation (`PlaybookReasoner`).
* **Live advisories:** `chrono_six_adaptive.py --watch` (or `PLATOONX_PLAYBOOK=1`) prints the matched entry for each follower when its advice changes; print-only, it never feeds control.

## How it is evaluated (Track B2, `python -m platoon_harness.experiment --set all ...`)

18 incidents per seed: the original five Track-B scenarios (labels from the deterministic policy, as before) and 13 extended ones with an injected fault (slow link, bursty loss, GPS position fault, V2V speed fault, predecessor not tracking, blackout while closing, leader loss, emergency vehicle, string amplification, range-sensor fault, blind follower, jitter, nominal with all signals), perturbed per seed inside each fault's regime. Variants: H0 rules only, H1 model, H2 model + generic RAG, H3 model + playbook, P playbook rules. Metrics: diagnostic accuracy, action in the scenario's allowed set, validity, adjudication, latency; per-scenario accuracy shows where the context helps. Caveat: the labels and the playbook encode the same project policy, so P's score is a coverage / robustness check, not independent validation; the question the experiment answers is whether the targeted context helps the MODEL (H3 vs H1 and H2).

## Track-B2 result — Nemotron 3.5 Lightning, 10 seeds × 18 incidents (2026-11-30)

Files: `harness_logs/trackB2_nemotron_v1_summary.md` / `_per_scenario.csv` (`--set all --variants H0,H1,H3,P --seeds 10`).

| | H1 model | H3 model + playbook | P playbook rules |
|---|---|---|---|
| Diagnostic accuracy (mean ± 95 % CI over seeds) | 0.584 ± 0.052 | 0.855 ± 0.033 | 1.000 |
| Action in the allowed set | 0.561 ± 0.057 | 0.905 ± 0.033 | 1.000 |
| Valid but outside the allowed set | 0.433 ± 0.058 | 0.095 ± 0.033 | 0.000 |
| Invalid output | 0.006 ± 0.011 | 0.000 | 0.000 |
| Answered by the model (the rest fell back to the stub) | 132 / 180 | 154 / 180 | — |
| Accuracy of the model's own answers | 83 / 132 = 0.629 | 142 / 154 = 0.922 | — |
| Median latency of the model's answers | 24.8 s | 25.2 s | 0.2 ms (mean) |

The playbook raised the model's diagnostic accuracy from 0.58 to 0.86 (0.63 to 0.92 counting only the answers the model gave itself). The summary's mean latencies (42.9 s vs 27.8 s) differ because of a few very slow failed H1 calls; the model's own answers take the same time with and without the playbook.

**Where it helped** (model's own answers, H1 → H3): S12 leader loss 0/8 → 9/9, S5 sub-floor gap 0/9 → 5/5, S14 string amplification 2/6 → 9/9, S15 range-sensor fault 2/5 → 8/8, S10 predecessor not tracking 3/7 → 8/8, S17 jitter 1/4 → 10/10, S1 nominal 5/9 → 10/10, S8 GPS position fault 4/5 → 10/10, S9 V2V speed fault 2/7 → 6/8, S13 emergency vehicle 0/8 → 2/4. **Where it hurt:** S4 lift fault, 8/8 → 2/10.

**Error budget of H3 (26 wrong of 180):** 14 are stub fallbacks (the stub knows the comms modes only), 12 are the model's: S4 lift fault 8 (answered NONE), S9 V2V speed fault 2 (DEGRADED_LINK), S13 emergency vehicle 2 (NONE once, V2V_DATA_FAULT once).

### Why S4 (lift fault) failed: the nominal catch-all was offered as a match

Rebuilding the exact H3 prompt: PB-02 *Lift fault* and PB-00 *Nominal* are both listed as 'signature 1/1 met', and PB-00's diagnosis reads 'Fresh information, no fault signature'. PB-00's signature is only aoi_s < 0.1, so it is true whenever the link is fresh — including during a lift fault. S4 is a core incident: no 'signals' block, the core system prompt asks to ground the advice in the comms telemetry, and the lift shows only as 'lift@t' in the incident's recent faults while the prompt's top-level recent_faults (the history) is an empty list (in H1 too). In 8 of 10 seeds the model answered NONE / MAINTAIN, its rationale citing aoi_s < 0.1 (once literally 'PB-00 NONE signature met'). Without the playbook (H1) it found the lift in 8 of 8 answers. Across all H3 answers, accuracy was 41/51 = 0.80 when PB-00 was offered next to a fully matching fault entry and 101/103 = 0.98 otherwise.

Safety was not affected: the advice is advisory, and the deterministic supervisor applied EMERGENCY_STOP in S4 in all 40 records (every variant, every seed).

### Why S13 (emergency vehicle) failed: fallbacks, and a partial match that read like a match

6 of the 10 H3 incidents fell back to the stub (which answers NONE). Of the 4 model answers, 2 were right, 1 was NONE (PB-00 offered again) and 1 was V2V_DATA_FAULT: it chose PB-07, listed as 'signature 3/4 met' without saying which condition failed (its gap condition was false: v2v_gap_err 0.43 m against a 2.21 m threshold). The recommended action was MAINTAIN in 9 of the 10 H3 records (fallbacks included), which is right — the deterministic yield FSM does the work — so S13 is a labelling miss, not an action miss. Without the playbook (H1) the model never labelled the ambulance (0/8): it does not treat EMV preemption as a fault category on its own.

### S9 (V2V speed fault): two true entries

In 8 of 10 seeds the perturbed information age (0.10-0.13 s) also matches PB-12 *Degraded link*, so two entries fully match; the label is the higher-priority PB-06. The model picked PB-12 in 2 of 8 answers.

### Stub fallbacks

26 of 180 H3 calls (14 %) and 48 of 180 H1 calls (27 %) fell back to the stub; the v1 run did not record why. Under H3 they cluster in S13 (6/10) and S5 (5/10). If failures were independent at 14 %, some scenario would reach 6/10 in about 2 % of runs, so a prompt-dependent cause is likely but not proven. The harness now records the reason per incident (`fallback_reason` column; the API key is redacted).

### Playbook v2 (variant H4) — presentation only; entries, signatures, P and H3 unchanged

1. The nominal catch-all (category NONE) is offered only when no fault entry fully matches.
2. Every condition is marked [met] / [NOT met]; partial matches say 'a condition is NOT met; not a diagnosis'.
3. Each entry states its rank: #1 is the playbook diagnosis (always the entry P recommends); lower full matches are 'also true, lower priority'.
4. H4 passes the incident's own recent faults as the history (no empty top-level list next to 'lift@t').

Offline check (`python test_playbook_v2.py`, 10/10): retrieve(), the H0/H1/H3/P records, the exact H1/H3 model requests and the Track-B results reproduce the fingerprints taken before v2; on 50 seeds × 18 incidents the v2 #1 entry equals P's in 900/900 and the catch-all never sits next to a fault match. With HARNESS_REASONER=litellm the driver now stops before writing anything if this python cannot call the model (a first v2 attempt ran in conda base without the `openai` package: all 360 model calls went to the stub, so its files are not a result), and after the first seed if no model call succeeded.

**How v2 must be judged.** v2 was designed after looking at seeds 0-9, so it is evaluated on fresh perturbation seeds (10-19) against H3 on the same seeds: `--variants H3,H4,P --seeds 10 --seed-start 10 --tag nemotron_v2`. Gains on S4, S13 and S9 are expected by construction and are not independent evidence; the informative checks are that the other 15 scenarios do not get worse and what the fallback reasons are. The v1 numbers above remain the result of the pre-defined protocol.

### v2 result on fresh seeds 10-19 (2026-11-30)

Files: `harness_logs/trackB2_nemotron_v2_*` (seeds 10-19) and `harness_logs/trackB2_nemotron_v2_s16_*` (seed 16 re-run: the first run of that seed lost its internet connection, 30 APIConnectionError fallbacks, so it is replaced). 18 incidents x 10 seeds per variant.

| | H3 model + playbook | H4 model + playbook v2 | P playbook rules |
|---|---|---|---|
| Diagnostic accuracy (mean ± 95 % CI over seeds) | 0.822 ± 0.062 | 0.989 ± 0.017 | 1.000 |
| Action in the allowed set | 0.872 ± 0.042 | 0.989 ± 0.017 | 1.000 |
| Correct, pooled | 148 / 180 | 178 / 180 | 180 / 180 |
| Answered by the model (the rest fell back to the stub) | 142 / 180 | 176 / 180 | — |
| Accuracy of the model's own answers | 135 / 142 = 0.951 | 176 / 176 = 1.000 | — |
| Fallbacks: output cut at the token limit | 38 | 4 | — |
| Median latency of the model's answers | 25.5 s | 19.4 s | about 1 ms |

* **Paired per seed (H4 - H3): +0.167 ± 0.068** (95 % CI, t with 9 degrees of freedom); H4 is better in 9 of 10 seeds and equal in one (seed 16), never worse.
* **No scenario got worse:** H4 >= H3 in all 18 scenarios. H4 is correct in every incident except two lift-fault incidents (S4 0.8), and both of those are fallbacks to the stub, not model answers. H3 -> H4 on the targeted scenarios: S4 lift fault 0.4 -> 0.8, S9 V2V speed fault 0.2 -> 1.0, S13 emergency vehicle 0.3 -> 1.0. H3's own errors repeat the v1 pattern (S4: NONE three times citing the nominal entry, DEGRADED_LINK once).
* **Why the fallbacks clustered in v1:** the fallback reason is now logged. Under H3, 38 calls ended with the model's visible reasoning ('Here's a thinking process: ...') filling the 4096-token budget before the JSON (finish_reason=length), in the same scenarios that clustered in v1 (S9, S13, S5, S18). With the v2 presentation this happened 4 times.
* **Reading it honestly:** seeds 10-19 are fresh, the 18 scenario definitions are not. The deterministic playbook P scores 1.000 on the same incidents and v2's #1 entry is P's diagnosis, so on this scenario set the model with the v2 playbook matches the deterministic rules but does not exceed them; what it adds is the written explanation, at about 20 s per answer, and it stays advisory.

## Signals

| signal | meaning |
|---|---|
| `aoi_s` | information age of the predecessor's last message (s); 0 before the first message |
| `aoi_peak_s` | peak information age over the last 1 s (s) |
| `outages_10s` | number of V2V silences longer than 0.5 s in the last 10 s |
| `loss` | packet-loss fraction 0..1 |
| `min_gap_m` | minimum centre-to-centre gap in the platoon (m); contact at 4.6 m |
| `lift_flag` | 1 if a vehicle is lifted / its wheels spin without motion (M4 telemetry) or a lift fault is in the recent faults |
| `sensor_valid` | 1 if the range sensor has a valid track of the car ahead, 0 if not |
| `sensor_gap_m` | clear gap measured by the range sensor (m) |
| `closing_mps` | closing speed on the range sensor (m/s, positive = the gap shrinks) |
| `v2v_gap_err_m` | V2V-predicted clear gap minus the range-sensor gap (m; positive = V2V claims MORE gap) |
| `v2v_speed_err_mps` | V2V-predicted relative speed minus the range-sensor gap rate (m/s) |
| `pred_accel_shortfall_mps2` | predecessor's commanded acceleration minus what it achieves (m/s^2, sustained) |
| `leader_silent_s` | time since the leader's last heartbeat was heard by any member (s; heartbeat every 0.05 s) |
| `members_link_ok` | 1 if the platoon members still hear each other |
| `emv_beacon` | 1 if an emergency-vehicle beacon (or a fast-closing object from behind) is detected |
| `string_gain` | worst car-to-car speed-disturbance L2 gain reported by the runtime string-stability monitor |

## Entries (checked in this order: priority tier, then the most specific signature)

| id | tier | signature | fault category | action |
|---|---|---|---|---|
| PB-02 | 0 | `lift_flag` == 1 | LIFT_FAULT | EMERGENCY_STOP |
| PB-01 | 0 | `min_gap_m` <= 4.6 | CASCADE_LOSS | EMERGENCY_STOP / SWITCH_CACC_TO_ACC |
| PB-03 | 1 | `aoi_s` >= 0.5 and `sensor_valid` == 1 and `closing_mps` > 0.5 | PREDECESSOR_BLACKOUT | SWITCH_CACC_TO_ACC |
| PB-06 | 1 | `v2v_speed_err_mps` abs> 1.5 and `aoi_s` < 0.4 and `sensor_valid` == 1 | V2V_DATA_FAULT | SWITCH_CACC_TO_ACC |
| PB-15 | 1 | `aoi_s` >= 0.5 and `sensor_valid` == 0 | PREDECESSOR_BLACKOUT | EMERGENCY_STOP |
| PB-05 | 1 | `pred_accel_shortfall_mps2` >= 0.5 | PREDECESSOR_NOT_TRACKING | SWITCH_CACC_TO_ACC / EMERGENCY_STOP |
| PB-07 | 2 | `v2v_gap_err_m` > 1.5 + 0.05·sensor_gap_m and `v2v_speed_err_mps` abs<= 1.5 and `aoi_s` < 0.4 and `sensor_valid` == 1 | V2V_DATA_FAULT | INCREASE_HEADWAY / SWITCH_CACC_TO_ACC |
| PB-04 | 2 | `aoi_s` >= 0.5 and `sensor_valid` != 0 (or unknown) | PREDECESSOR_BLACKOUT | SWITCH_CACC_TO_ACC / INCREASE_HEADWAY |
| PB-08 | 2 | `leader_silent_s` >= 0.15 and `members_link_ok` == 1 | LEADER_LOSS | REQUEST_LEADER_ELECTION |
| PB-09 | 2 | `emv_beacon` == 1 | EMV_PREEMPTION | MAINTAIN |
| PB-10 | 3 | `aoi_s` >= 0.15 and `aoi_s` < 0.45 and `aoi_peak_s` < 0.5 and `outages_10s` == 0 | DEGRADED_LINK | INCREASE_HEADWAY / MAINTAIN |
| PB-11 | 3 | `aoi_s` < 0.5 and (`aoi_peak_s` >= 0.5 or `outages_10s` >= 2) | DEGRADED_LINK | INCREASE_HEADWAY / MAINTAIN |
| PB-14 | 3 | `sensor_valid` == 0 and `aoi_s` < 0.5 | SENSOR_FAULT | MAINTAIN / INCREASE_HEADWAY |
| PB-12 | 3 | `aoi_s` >= 0.1 and `aoi_s` < 0.5 | DEGRADED_LINK | INCREASE_HEADWAY / MAINTAIN |
| PB-13 | 3 | `string_gain` > 1.05 | STRING_AMPLIFICATION | INCREASE_HEADWAY |
| PB-00 | 4 | `aoi_s` < 0.1 | NONE | MAINTAIN |

### PB-02 — Lift fault (wheels lifted / spinning without motion)

* **Signature:** `lift_flag` == 1
* **Diagnosis:** A vehicle has lost traction or ground contact; its speed no longer follows its commands.
* **Recommended action:** `EMERGENCY_STOP`
* **What the vehicle layer already does:** M4 PlatoonSupervisor detects it from physics and commands EMERGENCY_STOP for the faulted car and CACC->ACC for the car behind.
* **Do not:** Do not widen the gap and continue: the faulted car is not controllable.
* **Evidence:** CHRONO-9A: detected in 0.10 s; EMERGENCY_STOP V2 + V3 CACC->ACC; min gap 8.59 m, no collision (also with honest detection, is_lifted=False).

### PB-01 — Gap at or below the contact floor

* **Signature:** `min_gap_m` <= 4.6
* **Diagnosis:** Centre-to-centre gap at the vehicle length: contact is imminent or has happened.
* **Recommended action:** `EMERGENCY_STOP`; also acceptable: `SWITCH_CACC_TO_ACC`
* **What the vehicle layer already does:** The harness hard-safety gate forces EMERGENCY_STOP on every path, whatever is proposed.
* **Do not:** Never MAINTAIN or only widen the time gap below the floor.
* **Evidence:** Track B (40 seeds): adjudication completeness 1.000 - the hard gate overrode every unsafe proposal.

### PB-03 — V2V blackout while the gap closes

* **Signature:** `aoi_s` >= 0.5 and `sensor_valid` == 1 and `closing_mps` > 0.5
* **Diagnosis:** Messages stopped and the range sensor shows the car ahead getting closer (it is braking).
* **Recommended action:** `SWITCH_CACC_TO_ACC`
* **What the vehicle layer already does:** +acc2/+acc3 switch to ACC on the range sensor at once (silence > 0.5 s and closing > 0.5 m/s); the collision guard backs it up.
* **Do not:** INCREASE_HEADWAY alone is too slow while the gap is closing.
* **Evidence:** Chrono, blackout 2-4 s + 8 m/s leader brake (60 runs per arm): without a fallback 5 collisions; with +acc, +acc2 or +acc3 0 in 180.

### PB-06 — V2V speed fault (relative speed disagrees with the sensor)

* **Signature:** `v2v_speed_err_mps` abs> 1.5 and `aoi_s` < 0.4 and `sensor_valid` == 1
* **Diagnosis:** Fresh V2V data contradict the range sensor in relative speed: the messages cannot be trusted.
* **Recommended action:** `SWITCH_CACC_TO_ACC`
* **What the vehicle layer already does:** +acc2/+acc3 switch to ACC after 0.2 s of disagreement and hand back only after 1 s of agreement.
* **Do not:** Do not correct the position and keep CACC: a speed error is not a position bias.
* **Evidence:** Unit tests test_fallback2 / test_fallback3 (ACC after 0.2 s, back 1.5 s after it clears). No Chrono campaign with a speed fault.

### PB-15 — Blind follower: V2V dark and no range-sensor track

* **Signature:** `aoi_s` >= 0.5 and `sensor_valid` == 0
* **Diagnosis:** The follower has no information about the car ahead: no fresh V2V and no sensor target.
* **Recommended action:** `EMERGENCY_STOP`
* **What the vehicle layer already does:** The fallback counts a lost target as closing and takes ACC on the last track; nothing better is available on board.
* **Do not:** Do not keep CACC on extrapolated V2V data.
* **Evidence:** Design rule (minimal-risk manoeuvre); not tested in Chrono as a combination. Sensor dropouts alone (20 %, blind bursts) gave 0 collisions.

### PB-05 — Predecessor not doing what it commands

* **Signature:** `pred_accel_shortfall_mps2` >= 0.5
* **Diagnosis:** The car ahead commands more acceleration than it achieves (failed or missing drive): its commanded-acceleration feed-forward is wrong.
* **Recommended action:** `SWITCH_CACC_TO_ACC`; also acceptable: `EMERGENCY_STOP`
* **What the vehicle layer already does:** sscacc limits the positive feed-forward to the achieved acceleration after 1 s of shortfall; Phase 2 adds a collision guard on the range sensor.
* **Do not:** Do not keep feeding its commanded acceleration forward.
* **Evidence:** Chrono 2026-11-28: a car without a working powertrain broadcast +2 m/s^2 while standing still; the car behind crept into it at 8.7 s (twin 9.4 s).
* **Evidence:** After the fix, Phase-2 self-test: the stuck vehicle is detected and the car behind does not collide (min gap 3.1 m).

### PB-07 — V2V position fault (GPS jump / spoofed position)

* **Signature:** `v2v_gap_err_m` > 1.5 + 0.05·sensor_gap_m and `v2v_speed_err_mps` abs<= 1.5 and `aoi_s` < 0.4 and `sensor_valid` == 1
* **Diagnosis:** Fresh V2V data claim more gap than the range sensor sees while the speeds agree: the predecessor's broadcast position is biased.
* **Recommended action:** `INCREASE_HEADWAY` {'target_headway_s': 1.0}; also acceptable: `SWITCH_CACC_TO_ACC`
* **What the vehicle layer already does:** +acc3 removes the bias and keeps CACC on the sensor-corrected gap (R2); +acc2 switches to ACC; the original +acc does not notice.
* **Do not:** Do not MAINTAIN on the original +acc fallback: the follower drives the full bias too close.
* **Evidence:** Chrono, leader position +6 m then an 8 m/s brake (10 seeds x 2 policies): +acc undetected; +acc2 ACC for 38 % of the run, worst TTC 3.8-4.0 s; +acc3 0 % ACC, worst TTC 12.4-12.5 s, min gap 5.8-6.1 m larger than undetected.

### PB-04 — V2V blackout (no closing)

* **Signature:** `aoi_s` >= 0.5 and `sensor_valid` != 0 (or unknown)
* **Diagnosis:** No fresh message from the car ahead for more than 0.5 s.
* **Recommended action:** `SWITCH_CACC_TO_ACC`; also acceptable: `INCREASE_HEADWAY`
* **What the vehicle layer already does:** +acc2/+acc3 keep CACC while V2V extrapolation and the sensor agree and nothing closes, take ACC (gap >= 1.0 s) after 1 s of silence; +acc3 hands back 0.5 s after fresh agreeing data.
* **Do not:** Do not run the learned ccp gap policy without a fallback in a blackout.
* **Evidence:** Chrono blackout campaigns (blackout + brake, slow link + blackout): 0 collisions in 240 runs with +acc, +acc2 or +acc3; ACC share after a blackout + brake 6.6-7.2 % with +acc3 (7.6-7.9 % with +acc).
* **Evidence:** ACC at 1.0 s is string stable for actuator lags up to 0.49 s (String_Stability section 3.4).

### PB-08 — Leader lost

* **Signature:** `leader_silent_s` >= 0.15 and `members_link_ok` == 1
* **Diagnosis:** The leader missed three heartbeats (0.15 s) while the other members still hear each other.
* **Recommended action:** `REQUEST_LEADER_ELECTION`
* **What the vehicle layer already does:** M5 TopologySupervisor promotes the first follower and retargets the others; brief glitches below 0.15 s do not trigger it.
* **Do not:** Do not elect on glitches shorter than three heartbeats (thrashing).
* **Evidence:** CHRONO-9B: promotion in 0.15 s, gap 17.60 m, no collision. Scenario B: two cascaded elections, 0.15 s each. Scenario C: 6 glitches < 0.15 s -> 0 promotions.

### PB-09 — Emergency vehicle approaching

* **Signature:** `emv_beacon` == 1
* **Diagnosis:** An emergency vehicle is approaching from behind and needs a corridor.
* **Recommended action:** `MAINTAIN`
* **What the vehicle layer already does:** The deterministic yield FSM moves the platoon over first, slows it to 8 m/s, lets the EMV pass and re-forms.
* **Do not:** Do not stop in the lane or request an election during the yield.
* **Evidence:** EMV Monte-Carlo (80 runs, baseline and sscacc, beacon on/off): 80/80 PASS, 0 collisions; detection 2.0-2.4 s with the beacon vs 7.3-8.8 s sensor-only; worst EMV separation 3.89 m (threshold 3.0 m).

### PB-10 — Slow but steady link

* **Signature:** `aoi_s` >= 0.15 and `aoi_s` < 0.45 and `aoi_peak_s` < 0.5 and `outages_10s` == 0
* **Diagnosis:** Every message arrives, but late (for example 0.2 s at 10 Hz).
* **Recommended action:** `INCREASE_HEADWAY` {'target_headway_s': 'law'}; also acceptable: `MAINTAIN`
* **What the vehicle layer already does:** The CHRONO-6 law raises the gap to 1.2 s; delay compensation and +acc2/+acc3 keep CACC (the old +acc stayed in ACC).
* **Do not:** Do not switch to ACC on a slow but steady link (the old fallback never handed back).
* **Evidence:** Chrono slow link + blackout: ACC share 54.8 % with +acc, 9.0-9.1 % with +acc2, 7.0-7.1 % with +acc3.
* **Evidence:** High-delay link: the law keeps 1.200 s; ccp keeps 0.62 s with 23.4 % less spacing error (300-run campaign).

### PB-11 — Bursty packet loss

* **Signature:** `aoi_s` < 0.5 and (`aoi_peak_s` >= 0.5 or `outages_10s` >= 2)
* **Diagnosis:** Losses come in bursts: short silences of 0.5-1 s between normal stretches.
* **Recommended action:** `INCREASE_HEADWAY` {'target_headway_s': 'law'}; also acceptable: `MAINTAIN`
* **What the vehicle layer already does:** +acc2/+acc3 stay on CACC through short outages while V2V and the sensor agree (confirm before switching).
* **Do not:** Do not force ACC on every short outage: it doubles the switching and the jerk.
* **Evidence:** Chrono, 30 % loss in bursts of 4 (10 seeds x 2 policies): +acc in ACC 34 % of the run with 33 switches; +acc2 14-16 %, ccp min TTC +3.5 s in 10/10 seeds, ccp jerk 11.1 -> 6.4 m/s^3.
* **Evidence:** Slow closing of the gap (0.02 s/s) adds 1.2 m of minimum gap in every bursty seed.

### PB-14 — Range-sensor fault

* **Signature:** `sensor_valid` == 0 and `aoi_s` < 0.5
* **Diagnosis:** The range sensor has no valid target while V2V is fresh.
* **Recommended action:** `MAINTAIN`; also acceptable: `INCREASE_HEADWAY`
* **What the vehicle layer already does:** CACC continues on V2V; the fallback cannot cross-check or take ACC until the sensor returns.
* **Do not:** Do not switch to ACC: ACC needs the sensor.
* **Evidence:** Robustness tests: sensor noise 15 cm, 20 % dropout and blind bursts - 0 collisions.

### PB-12 — Degraded link (aged information)

* **Signature:** `aoi_s` >= 0.1 and `aoi_s` < 0.5
* **Diagnosis:** Information arrives aged; the information age, not the loss rate, drives the degradation.
* **Recommended action:** `INCREASE_HEADWAY` {'target_headway_s': 'law'}; also acceptable: `MAINTAIN`
* **What the vehicle layer already does:** The CHRONO-6 law sets h = 0.5 + 7 (age - 0.10) s, at most 1.2 s; delay compensation runs underneath.
* **Do not:** Do not change KGAIN (frozen at 7).
* **Evidence:** CHRONO-5: information age is the driver, not packet loss. Scenario A: h grew 0.50 -> 1.20 s as the age rose to 372 ms, 0 collisions.
* **Evidence:** Delay compensation: 46-68 % lower spacing error across the five links (CHRONO-8 re-run).

### PB-13 — String amplification measured

* **Signature:** `string_gain` > 1.05
* **Diagnosis:** A disturbance grows from car to car (runtime monitor: 'AMPLIFIES' above 1.05).
* **Recommended action:** `INCREASE_HEADWAY` {'target_headway_s': 1.2}
* **What the vehicle layer already does:** No automatic action; the monitor only reports.
* **Do not:** Do not expect the time gap to fix the frozen CACC: it lowers the peak but cannot make it string stable.
* **Evidence:** Theorem 2: the frozen CACC amplifies (peak 1.17 at 0.5 s, 1.10 at 1.2 s). Operator option: the string-stable law sscacc_u2 had 0 amplifying pairs out of 200 (100 Chrono runs).

### PB-00 — Nominal

* **Signature:** `aoi_s` < 0.1
* **Diagnosis:** Fresh information, no fault signature.
* **Recommended action:** `MAINTAIN`
* **What the vehicle layer already does:** CACC with the nominal 0.5 s gap.
* **Do not:** Do not widen the gap without a reason (capacity).
* **Evidence:** CHRONO-8: 0 collisions in the audited 750-run campaign.
