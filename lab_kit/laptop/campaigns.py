"""
campaigns.py - every hardware run of the week as data. The lab orchestrator and the SIL harness run the SAME Run
objects, so what was verified in simulation is exactly what runs on the rovers.

Plans (python laptop/orchestrator.py plans  lists them with their run counts):
  calibration / single rover:  C5 (PWM map)  T1 (actuator lag)  T2 (braking)  T0SAFE (safety faults, wheels clear)
                               T10 (E-stop latency + operator-link loss, wheels clear)
  platoon:  SMOKE  P5 (CTH/CACC baseline)  P6 (2x2 adaptive x compensation)  P7 (envelope, delay ramp)
            P8 (ACC fallback, blackout + brake)  T5N (nominal, no false switch)  T6 (string stability)
            T8 (V2V data faults)  P9 (six controllers + sscacc x nominal / degraded / blackout)
            P9NL (P9 with the control law on V2V only)
  research (2026-12-07):  F1 (event trigger: maximum silence on the degraded link)
                          W2 (headway switching: stepped vs rate-limited vs fixed time gap)
  T3 / P5b (native link) is not a rover_main run: orchestrator.py probe.
Run ids: <plan>_<arm>_<cond>_s<seed>; files <run_id>_<R1|R2|R3>.csv on the rovers and in the laptop log folder.

2026-12-07 (code review of the scenario tests; P9NL and everything already run are unchanged):
  * every Run carries its compared variant (`arm`): statistics and the counterbalanced run order work for every plan
    (before, only run ids of the form <plan>_<strategy>_<cond>_s<k> were understood, so P6 had no statistics);
  * P7: the leader receives the same delay ramp, and the ramp ends earlier, so NORMAL -> CRITICAL -> NORMAL happens
    while the platoon moves (SIL: R1 0.236 -> 0.18 -> 0.236 m/s); needs the rover kit of 2026-12-07;
  * P7, P8, T5N, T6, T8: --envelope-start first-msg (rover kit of 2026-12-07), see ENV_START;
  * new plans F1 and W2 (RESEARCH_FINDINGS.md).
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

ROVERS3 = ["R1", "R2", "R3"]
STRATEGIES = ["baseline", "event", "dmpc", "consensus", "ftc", "marl", "sscacc"]
DEFAULT_SEEDS = [1, 2, 3, 4, 5]
LANE_M = 3.0          # leader travel (m); P4 Stage 4 used 3.0 m. Override: --distance
# P7 delay ramp, injected delay (s) against run time (s). 2026-12-07: was "0:0,4:0.10,8:0.20,11:0.30,14:0.30,16:0"; with
# the leader slowed to 0.75 x cruise the band came back only as the leader stopped at 3.0 m. This one gives NORMAL ->
# WARNING -> CRITICAL (about 5-12 s) -> NORMAL (about 13-14 s) with about 1 m of lane left for the recovery.
P7_SCHEDULE = "0:0,3:0.10,6:0.20,8:0.30,10:0.30,11:0"


@dataclass
class Run:
    run_id: str
    rovers: List[str] = field(default_factory=lambda: list(ROVERS3))
    common: List[str] = field(default_factory=list)
    per: Dict[str, List[str]] = field(default_factory=dict)
    stage: str = ""
    cond: str = ""
    note: str = ""
    expect: Dict[str, dict] = field(default_factory=dict)     # rover -> {"outcome": "STOP", "reason": "V2V_TIMEOUT"}
    operator: Dict[str, float] = field(default_factory=dict)  # lab + SIL: estop_at / hb_stop_at / stop_at (s after START)
    heartbeat: bool = True
    arm: str = ""            # 2026-12-07: the compared variant (strategy or layer arm): statistics + run order
    fixed: bool = False      # 2026-12-09: pre-registered run, always offered (no stopping when a cell's CI narrows)
    sil_world: Dict[str, tuple] = field(default_factory=dict)  # 2026-12-21 SIL only (lab: by hand, see note):
    #                                                            {"lift": (rover, t_s)} -> the sim lifts it at t_s

    def argv(self, rover: str, log_dir: Optional[str] = None, sil: bool = False, extra: Sequence[str] = ()) -> List[str]:
        a = ["--run-id", self.run_id]
        if self.stage:
            a += ["--stage", self.stage]
        if self.cond:
            a += ["--cond", self.cond]
        a += list(self.common) + list(self.per.get(rover, [])) + list(extra)
        if log_dir:
            a += ["--log-dir", log_dir]
        if sil:
            a += ["--quiet"]
        return a

    def sil_kwargs(self) -> dict:
        d = dict(heartbeat=self.heartbeat)
        for k in ("estop_at", "hb_stop_at", "stop_at"):
            if k in self.operator:
                d[k] = self.operator[k]
        if "lift" in self.sil_world:
            who, t = self.sil_world["lift"]
            d["actions"] = [(float(t), lambda w, n=who: w.lift(n))]
        if any(k in self.sil_world for k in ("gaps", "names", "wall")):   # line-up / obstacle other than the default
            d["world_spec"] = {k: self.sil_world[k] for k in ("gaps", "names", "wall") if k in self.sil_world}
        return d

    def check(self, summaries: Dict[str, dict], contact: bool = False) -> List[str]:
        """Problems with a finished run ([] = as expected)."""
        bad = []
        if contact:
            bad.append("CONTACT (true gap <= 0)")
        for r in self.rovers:
            s = summaries.get(r) or {}
            exp = self.expect.get(r, {})
            want = exp.get("outcome", "DONE")
            got = s.get("outcome")
            if got != want:
                bad.append(f"{r}: outcome {got} ({s.get('reason', '')[:60]}), expected {want}")
            if exp.get("reason") and exp["reason"] not in str(s.get("reason", "")):
                bad.append(f"{r}: reason {s.get('reason', '')[:60]!r}, expected {exp['reason']!r}")
            if exp.get("event") and not any(e.get("event") == exp["event"] for e in (s.get("events") or [])):
                bad.append(f"{r}: no {exp['event']} event")          # 2026-12-21 (Group C joins)
            mg = s.get("min_lidar_gap_m")
            if r != "R1" and len(self.rovers) > 1 and mg is not None and mg <= 0.35:
                bad.append(f"{r}: min LiDAR clear gap {mg} m <= 0.35 m")
        return bad

    def expect_ok(self, res: dict) -> bool:
        return not self.check(res.get("summaries", {}), res.get("contact", False))


def _platoon(run_id, common, followers=(), leader=(), **kw) -> Run:
    per = {"R1": list(leader), "R2": list(followers), "R3": list(followers)}
    return Run(run_id=run_id, common=list(common), per=per, **kw)


def _solo(run_id, rover, common, **kw) -> Run:
    return Run(run_id=run_id, rovers=[rover], common=["--solo"] + list(common), **kw)


LAYERS_OFF = ["--adaptive", "off", "--envelope", "off", "--fallback", "off"]
# 2026-12-07: the leader grades its link from its first follower's message on (rover kit of 2026-12-07). With the legacy
# start, "nothing heard yet" counted as a dark link: in all 42 P9NL runs R1 was capped at 0.165 -> 0.215 m/s from about
# 1.7 s to 5 s after START although the link was fine. Plans first run after 2026-12-07 with the envelope on use the
# corrected start; P9NL (and F1, which extends it) keep the legacy start so that their seeds stay comparable.
ENV_START = ["--envelope-start", "first-msg"]
DEG = ["--inject-delay", "0.1", "--inject-loss", "0.05"]      # the degraded link of P9NL, P6 d100l5, F1 and W2
FLOOR = "{r} alone on the floor at the lane start, 4 m clear ahead (the LiDAR must see something ahead, e.g. a wall)."
STAND = "{r} on the stand, WHEELS CLEAR of the floor; a box about 1 m in front of the LiDAR."
LINEUP = ("R1, R2, R3 coaxial at the lane start, gaps 0.90 m (bumper to bumper), lane clear for the leader. "
          "Line-up (2026-12-09): all three centred on the tape line and pointing at the wall mark, R2 straight "
          "(at most 0.5-1 deg right), nobody in the lane.")
LIDAR_NOTE = (" LiDAR in the control loop: only after the rear target cards on R1 and R2 and T4b "
              "(R2 must see R1 steadily).")
LIFT_NOTE = (" LIFT (9A): at about 6 s after START lift R2 straight up 2-3 cm (wheels just off the floor), level and "
             "still, its LiDAR still facing R1's target card; hands on the chassis sides, away from the wheels. Hold it "
             "until its wheels stop (about 1 s; SIL 0.9 s), then put it down. R3 stops by itself, R1 drives on. If R2's "
             "wheels still turn after 2 s: E-STOP ALL.")
JOIN_NOTE = (" JOIN (scenario 7): R3 starts 1.80 m behind R2 (bumper to bumper, tape; the start gate accepts 1.65-1.95 "
             "m); the GUI PRE-CHECK expects 0.90 m and will flag R3: place by tape, then tick 'allow run without a passed "
             "pre-check'. Floor behind R2 must be clear for R3. R3 drives ACC on its LiDAR until R1 admits it, then CACC.")
REJOIN_NOTE = (" REJOIN (scenario 2, part 2 - part 1 is ELECT drop): line-up R2 in FRONT (on R1's start mark), R3 0.90 m "
               "behind R2, R1 1.80 m behind R3 (start gate: 1.65-1.95 m). BEFORE the first REJOIN run: put a rear target "
               "card on R3 and run T4b for R1 (`orchestrator.py lidarcal --rover R1`, R1 has never measured a rover "
               "ahead). The GUI PRE-CHECK assumes R1 leads: place by tape, tick 'allow run without a passed pre-check'.")
COMBINED_NOTE = (" COMBINED (scenario 3): R1 goes silent by itself at 6 s (R2 takes over). At about 9 s lift R3 straight "
                 "up 2-3 cm, level, LiDAR still on R2's card, hands on the chassis sides; hold it until its wheels stop "
                 "(about 1 s), then put it down. R1 and R2 drive on and finish. If R3's wheels still turn after 2 s: "
                 "E-STOP ALL. The rejoin part of the study's combined run is the separate REJOIN plan.")
ROAD_NOTE = (" ROAD events (leader only): tape a stop line 1.50 m ahead of R1's front bumper (start position), zone marks "
             "at 2.00 and 3.00 m, and a box (cardboard, at least 20 cm wide, tall enough for the LiDAR) with its face "
             "3.50 m ahead of R1's front, centred; nothing else in R1's LiDAR cone before it. BEFORE the first ROAD run: "
             "T4b for R1 (`orchestrator.py lidarcal --rover R1`; the box stop uses R1's LiDAR gap). The PRE-CHECK wants "
             "4 m clear for R1 and will flag the box: tick 'allow run without a passed pre-check'. rule: R1 stops at the "
             "line 2 s, 0.12 m/s in the zone, stops ~0.75 m before the box (DONE). scripted: R1 ignores line and zone; "
             "the safety layer's caution zone stops it ~0.6 m before the box (not latched); the run ends at 30 s (DONE).")


def plan(name: str, seeds: Optional[Sequence[int]] = None, rovers: Sequence[str] = ROVERS3,
         distance: Optional[float] = None) -> List[Run]:
    n = name.upper()
    S = list(seeds) if seeds else list(DEFAULT_SEEDS)
    D = ["--distance", str(distance if distance is not None else LANE_M)]
    runs: List[Run] = []
    if n == "SMOKE":
        runs.append(_platoon("smoke_baseline_cruise_s1", D + ["--profile", "cruise", "--strategy", "baseline"],
                             stage="SMOKE", note=LINEUP, arm="baseline"))
    elif n == "C5":
        for r in rovers:
            for k in (1, 2):
                runs.append(_solo(f"c5_{r}_pwmsteps_r{k}", r, D + ["--profile", "pwmsteps", "--distance", "3.5"],
                                  stage="C5", cond="pwmsteps", note=FLOOR.format(r=r), arm=r))
                runs.append(_solo(f"c5_{r}_breakaway_r{k}", r, D + ["--profile", "breakaway"], stage="C5",
                                  cond="breakaway", note=FLOOR.format(r=r), arm=r))
    elif n == "T1":
        for r in rovers:
            for k in range(1, 9):
                runs.append(_solo(f"t1_{r}_steps_s{k}", r, ["--distance", "3.5", "--profile", "asteps", "--seed",
                                                             str(k), "--duration", "40"],
                                  stage="T1", cond="asteps", note=FLOOR.format(r=r), arm=r))
    elif n == "T2":
        for r in rovers:
            for k in range(1, 6):
                runs.append(_solo(f"t2a_{r}_cmd_r{k}", r, D + ["--profile", "brake", "--v-cruise", "0.20",
                                                               "--brake-at", "6", "--brake-decel", "-0.60"],
                                  stage="T2", cond="commanded", note=FLOOR.format(r=r), arm=r))
                runs.append(_solo(f"t2b_{r}_cut_r{k}", r, D + ["--profile", "cutstop", "--v-cruise", "0.20",
                                                               "--brake-at", "6"],
                                  stage="T2", cond="pwmcut", note=FLOOR.format(r=r), arm=r))
    elif n == "T0SAFE":
        for r in rovers:
            for fault, reason in (("lidar_freeze", "LIDAR_MISSING_OR_STALE"), ("esp_freeze", "ESP32_TELEMETRY_STALE"),
                                  ("loop_stall", "CONTROL_LOOP_OVERRUN"), ("battery_low", "LOW_BATTERY")):
                runs.append(_solo(f"t0_{r}_{fault}", r, ["--profile", "hold", "--hold-pwm", "40", "--duration", "10",
                                                         "--sw-fault", f"{fault}@3", "--heartbeat", "off",
                                                         "--autostart", "2"],
                                  stage="T0", cond=fault, note=STAND.format(r=r), heartbeat=False, arm=r,
                                  expect={r: dict(outcome="STOP", reason=reason)}))
    elif n == "T10":
        for r in rovers:
            for k in range(1, 6):
                runs.append(_solo(f"t10_{r}_estop_r{k}", r, ["--profile", "hold", "--hold-pwm", "40", "--duration",
                                                             "15", "--lidar-required", "off"],
                                  stage="T10", cond="estop", note=STAND.format(r=r), operator=dict(estop_at=4.0),
                                  arm=r, expect={r: dict(outcome="STOP", reason="OPERATOR_ESTOP")}))
            runs.append(_solo(f"t10_{r}_hbloss_r1", r, ["--profile", "hold", "--hold-pwm", "40", "--duration", "15",
                                                        "--lidar-required", "off"],
                              stage="T10", cond="hbloss", note=STAND.format(r=r), operator=dict(hb_stop_at=4.0),
                              arm=r, expect={r: dict(outcome="STOP", reason="OPERATOR_LINK_LOST")}))
    elif n == "P5":
        base = D + ["--strategy", "baseline", "--h0", "0.5"] + LAYERS_OFF
        for k in S[:2]:
            runs.append(_platoon(f"p5_baseline_cruise_s{k}", base + ["--profile", "cruise"], stage="P5", cond="cruise",
                                 note=LINEUP, arm="baseline"))
        for k in S[:3]:
            runs.append(_platoon(f"p5_baseline_dip_s{k}", base + ["--profile", "dip"], stage="P5", cond="dip",
                                 note=LINEUP, arm="baseline"))
    elif n == "P6":
        # The thesis 2x2 on hardware (V2V only, envelope and fallback off). Simulation result to reproduce (paper,
        # Section 5.1): compensation (prediction) gives the spacing accuracy; the adaptive gap does not improve the
        # accuracy but adds margin (larger minimum gap in the dip). Analyse with laptop/ablation_report.py P6 (window
        # metrics: the whole-run minimum gap is the 0.90 m start / end gap in every arm and shows nothing).
        conds = {"d100l5": DEG,
                 "d200k2": ["--inject-delay", "0.2", "--inject-keep-every", "2"]}
        for cond, inj in conds.items():
            for k in S:
                for ad in ("off", "on"):
                    for dc in ("off", "on"):
                        runs.append(_platoon(f"p6_a{ad}_c{dc}_{cond}_s{k}",
                                             D + ["--profile", "dip", "--strategy", "baseline", "--adaptive", ad,
                                                  "--comp", dc, "--envelope", "off", "--fallback", "off"],
                                             followers=inj + ["--seed", str(k)], stage="P6", cond=cond, note=LINEUP,
                                             arm=f"a{ad}_c{dc}"))
    elif n == "P7":
        # 2026-12-07: the leader gets the same delay ramp on what it RECEIVES, so its link-aware speed cap acts as in
        # the simulation (all links degrade together). With the ramp on the followers only, R1 never left NORMAL and
        # kept 0.22 m/s, the followers' cap (0.75 x 0.22 + 0.05 headroom = 0.215 m/s) was not visibly slower, and the
        # platoon did not slow down at all (SIL check of 2026-12-07). Needs the rover kit of 2026-12-07 on R1.
        for k in S[:3]:
            inj = ["--inject-schedule", P7_SCHEDULE, "--seed", str(k)]
            runs.append(_platoon(f"p7_envelope_ramp_s{k}", D + ["--profile", "cruise"] + ENV_START, followers=inj,
                                 leader=inj, stage="P7", cond="ramp", note=LINEUP + LIDAR_NOTE, arm="envelope"))
    elif n == "P8":
        for bo in ("1.5", "2.5"):
            for fb in ("on", "off"):
                for k in S:
                    exp = {} if fb == "on" else {r: dict(outcome="STOP", reason="V2V_TIMEOUT") for r in ("R2", "R3")}
                    runs.append(_platoon(f"p8_fb{fb}_bo{bo.replace('.', '')}_s{k}",
                                         D + ["--profile", "blackout-brake", "--brake-at", "8.5", "--brake-decel",
                                              "-0.30", "--fallback", fb] + ENV_START,
                                         followers=["--inject-blackout", f"8.0,{bo}", "--seed", str(k)],
                                         stage="P8", cond=f"bo{bo}", note=LINEUP + LIDAR_NOTE, expect=exp,
                                         arm=f"fb{fb}"))
    elif n == "T5N":
        for k in S:
            runs.append(_platoon(f"t5n_nominal_cruise_s{k}", D + ["--profile", "cruise"] + ENV_START, stage="T5",
                                 cond="nominal", note=LINEUP + LIDAR_NOTE, arm="nominal"))
    elif n == "T6":
        # String stability WITH the full stack (fallback and cross-check on). The V2V-only version of this test is
        # already in P9NL nom (same profile, distance and layers except the fallback): analyse
        # p9nl_sscacc_nom_s* / p9nl_baseline_nom_s* with rover_evidence.py string.
        for strat in ("sscacc", "baseline"):
            for k in S:
                runs.append(_platoon(f"t6_{strat}_dip_s{k}", D + ["--profile", "dip", "--strategy", strat] + ENV_START,
                                     stage="T6", cond="dip", note=LINEUP + LIDAR_NOTE, arm=strat))
    elif n == "T8":
        for f, size in (("pos", "0.5"), ("vel", "0.15")):
            for k in S[:3]:
                runs.append(_platoon(f"t8_{f}_cruise_s{k}", D + ["--profile", "cruise"] + ENV_START,
                                     leader=["--fault", f, "--fault-start", "6", "--fault-len", "6", "--fault-size",
                                             size], stage="T8", cond=f, note=LINEUP + LIDAR_NOTE, arm=f))
    elif n == "P9":
        conds = {"nom": [], "deg": DEG, "bo": ["--inject-blackout", "6.0,2.5"]}
        for cond, inj in conds.items():
            for k in S:
                for strat in STRATEGIES:
                    runs.append(_platoon(f"p9_{strat}_{cond}_s{k}", D + ["--profile", "dip", "--strategy", strat],
                                         followers=inj + ["--seed", str(k)], stage="P9", cond=cond,
                                         note=LINEUP + LIDAR_NOTE, arm=strat))
    elif n == "P9NL":
        # P9 as in the simulation benchmark (chrono_multistrategy.py): the control law runs on V2V only,
        # no LiDAR ACC fallback / cross-check in the loop. The LiDAR stays on for the safety layer
        # (STOP 0.35 m / CAUTION 0.65 m) and is logged as ground truth. No blackout condition: without
        # the fallback the safety layer stops a follower 0.6 s into any blackout (P4 rule).
        conds = {"nom": [], "deg": DEG}
        for cond, inj in conds.items():
            for k in S:
                for strat in STRATEGIES:
                    runs.append(_platoon(f"p9nl_{strat}_{cond}_s{k}", D + ["--profile", "dip", "--strategy", strat],
                                         followers=inj + ["--seed", str(k), "--fallback", "off"],
                                         stage="P9NL", cond=cond, note=LINEUP, arm=strat))
    elif n == "P9NLX":
        # 2026-12-09: the P9NL extra seeds, fixed in advance. After n = 3 (2026-12-04) the seed_check rule flagged the
        # 11 cells in P9NLX_CELLS (ADD SEEDS); each gets seeds 4 AND 5 = 22 runs. Run ids and flags are those of
        # P9NL, so seed_check / the variation panel pool them with seeds 1-3. Order: seed 4 round, then seed 5 round
        # reversed (battery counterbalancing). Both seeds are always run, even if
        # the CI narrows after seed 4 (stopping on a narrow CI would bias the result). The seeds box is ignored.
        for run in plan("P9NL", seeds=P9NLX_SEEDS, distance=distance):
            if (run.arm, run.cond) in P9NLX_CELLS:
                run.fixed = True
                runs.append(run)
    elif n == "F1":
        # RESEARCH_FINDINGS F1 / F2: event trigger on the degraded link with a shorter maximum silence. The trigger is
        # checked once per 10 Hz cycle (PETC), so a configured silence of S - 0.05 s gives an effective silence of S
        # (F2: the configured 0.30 s became 0.40 s). Arms: effective 0.2 s and 0.3 s. Effective 0.4 s is
        # p9nl_event_deg (3 of 3 seeds stopped) and 0.1 s is periodic sending (p9nl_baseline_deg): not repeated.
        # Everything else as P9NL deg (dip, fallback off, legacy envelope start). A V2V_TIMEOUT STOP is a result.
        for k in S:
            for arm, cfg_s in (("sil02", "0.15"), ("sil03", "0.25")):
                runs.append(_platoon(f"f1_{arm}_deg_s{k}", D + ["--profile", "dip", "--strategy", "event",
                                                                "--event-silence", cfg_s],
                                     followers=DEG + ["--seed", str(k), "--fallback", "off"], stage="F1", cond="deg",
                                     note=LINEUP, arm=arm))
    elif n == "W2":
        # RESEARCH_FINDINGS W2 (Haneesh et al. 2026, Sci. Rep.): does switching the time gap in steps harm the platoon
        # more than the rate-limited adaptive gap? Baseline law with compensation, envelope and fallback off, degraded
        # link as P6 d100l5. hstep: the information-age gap without a rate limit (--hdot-max 100, the gap jumps with
        # the age); hrate: the thesis gap (0.2 s/s); hfixed: 0.5 s. hrate and hfixed are the settings of P6
        # aon_con / aoff_con d100l5 (run here in the same session as hstep). Not pooled with P6: Wi-Fi power save is
        # switched off before W2 (2026-12-10 pre-registration in PLATOON-X_RESULTS_LOG.md).
        base = D + ["--profile", "dip", "--strategy", "baseline", "--comp", "on", "--envelope", "off",
                    "--fallback", "off"]
        arms = (("hstep", ["--adaptive", "on", "--hdot-max", "100"]), ("hrate", ["--adaptive", "on"]),
                ("hfixed", ["--adaptive", "off"]))
        for k in S:
            for arm, a in arms:
                runs.append(_platoon(f"w2_{arm}_d100l5_s{k}", base + a, followers=DEG + ["--seed", str(k)],
                                     stage="W2", cond="d100l5", note=LINEUP, arm=arm))
    elif n == "ELECT":
        # 2026-12-14 Group C, simulation scenarios 1 / 5 / 6 (rover_lab/topology.py, --election on). The leader's V2V is
        # muted on the SENDER side (it keeps driving its profile on the lane, so the promoted rover still has it ahead:
        # the promoted leader is capped by ACC on its own LiDAR). Fallback off, so a failed election ends in the
        # safety layer's V2V data-age STOP (fail-safe) instead of riding through on the LiDAR.
        #   drop    (scenario 1): R1 silent from 6 s -> R2 promoted, R3 follows R2
        #   cascade (scenario 5): R1 silent from 5 s, R2 (by then leader) silent from 10 s -> R3 promoted
        #   flap    (scenario 6): R1 drops 6 x 0.15 s (<= 2 missed beats, below the 3-beat threshold), then silent
        #                         from 9 s -> exactly one election
        base = D + ["--profile", "cruise", "--strategy", "baseline", "--election", "on"] + LAYERS_OFF
        flaps = [x for t in (2, 3, 4, 5, 6, 7) for x in ("--v2v-mute", f"{t},0.15")]
        conds = {"drop": dict(leader=["--v2v-mute", "6,0"]),
                 "cascade": dict(leader=["--v2v-mute", "5,0"], per2=["--v2v-mute", "10,0"]),
                 "flap": dict(leader=flaps + ["--v2v-mute", "9,0"])}
        for k in S[:3]:
            for cond, c in conds.items():
                r = _platoon(f"el_{cond}_s{k}", base, leader=c["leader"], stage="ELECT", cond=cond,
                             note=LINEUP + LIDAR_NOTE, arm=cond)
                if "per2" in c:
                    r.per["R2"] = r.per["R2"] + c["per2"]
                runs.append(r)
    elif n == "LIFT":
        # 2026-12-21 Group C scenario 9A (simulation study: chrono_nine_liftfault.py). R2 is lifted by hand during the
        # cruise: its wheels keep turning, its body stays. --lift-monitor on (rover_lab/fault_monitor.py, followers
        # only): wheels moving but body (R1's V2V position - LiDAR gap) still for 0.6 s + 0.2 s -> R2 latches STOP
        # "LIFT_FAULT" (motors 0); R3 stops on R2's STOP (safety layer's upstream rule); R1 drives on. Difference from
        # the study: there V3 switched CACC -> ACC and stopped behind V2; here R3 stops at once (upstream STOP).
        # Controller as ELECT: baseline CACC, fixed h0 0.5 s; adaptive gap, envelope, ACC fallback off.
        #   lift   : lift R2 at about 6 s (see LIFT_NOTE); expected R1 DONE, R2 STOP LIFT_FAULT, R3 STOP UPSTREAM_STOP
        #   nolift : the same run without a lift (no false latch on the hardware)
        base = D + ["--profile", "cruise", "--strategy", "baseline", "--lift-monitor", "on"] + LAYERS_OFF
        for k in S[:3]:
            runs.append(_platoon(f"lift_r2_s{k}", base, stage="LIFT", cond="lift", arm="lift",
                                 note=LINEUP + LIDAR_NOTE + LIFT_NOTE, sil_world={"lift": ("R2", 6.0)},
                                 expect={"R2": dict(outcome="STOP", reason="LIFT_FAULT"),
                                         "R3": dict(outcome="STOP", reason="UPSTREAM_STOP")}))
        runs.append(_platoon(f"lift_none_s{S[0]}", base, stage="LIFT", cond="nolift", arm="nolift",
                             note=LINEUP + LIDAR_NOTE + " Control run: do NOT lift any rover."))
    elif n == "JOIN":
        # 2026-12-21 Group C scenario 7, rear join with admission handshake (simulation study: chrono_twelve_a_join.py,
        # CHRONO-12A; rover_lab/join.py). R3 starts 1.8 m behind R2 as a candidate: ACC on its own LiDAR (no V2V
        # coupling) until it is inside 1.6 m and speed-matched (|dv| <= 0.06 m/s), then asks R1; R1 admits at h 0.5 s
        # (R3's info age <= 0.12 s) or 0.8 s (<= 0.25 s) or defers; REQUEST -> RESPONSE -> CONFIRM -> ACK over the V2V
        # extras; R3 then runs CACC at the admitted gap. degraded: R3 hears everything 0.05 s late. At 10 Hz the
        # injector releases at R3's polls, so the age = loop phase (0-0.1 s) + ceil(delay / 0.1 s) x 0.1 s: 0.05 s ->
        # 0.10-0.20 s, DEGRADED (h 0.8) unless the phase is < ~0.02 s (then GOOD, h 0.5), never POOR. The study's 0.18 s
        # (and 0.13 s) act as 0.2 s -> 0.2-0.3 s, about half POOR (no admission) - see rover_lab/join.py.
        # Controller as ELECT (baseline CACC; adaptive / envelope / fallback off).
        base = D + ["--profile", "cruise", "--strategy", "baseline"] + LAYERS_OFF
        conds = {"good": [], "degraded": ["--inject-delay", "0.05"]}
        for k in S[:3]:
            for cond, extra in conds.items():
                r = _platoon(f"join_{cond}_s{k}", base, stage="JOIN", cond=cond, arm=cond,
                             note=LINEUP + LIDAR_NOTE + JOIN_NOTE, sil_world={"gaps": (0.90, 1.80)},
                             expect={"R3": dict(event="JOIN_ADMITTED"), "R1": dict(event="JOIN_ACK")})
                r.per["R1"] = r.per["R1"] + ["--join", "admit"]
                r.per["R3"] = r.per["R3"] + ["--join", "candidate", "--initial-gap", "1.8", "--seed", str(k)] + extra
                runs.append(r)
    elif n == "REJOIN":
        # 2026-12-21 Group C scenario 2 (simulation study: chrono_nine_d_rejoin.py, CHRONO-9D: the old leader V1 drops
        # out, V2 is promoted, V1 re-enters at the tail -> V2, V3, V1). The rovers cannot overtake, so it is staged in two
        # parts: part 1 = plan ELECT drop (R1 silent -> R2 promoted); part 2 = these runs, which start from the order
        # after the dropout (--order R2,R3,R1: R2 leads, R1 behind R3) and let R1 rejoin at the tail with the join
        # handshake (admitted by R2). No election here (--order and --election are exclusive; a fresh run = epoch 0).
        base = D + ["--profile", "cruise", "--strategy", "baseline", "--order", "R2,R3,R1"] + LAYERS_OFF
        for k in S[:3]:
            runs.append(Run(run_id=f"rejoin_r1_s{k}", common=list(base), stage="REJOIN", cond="rejoin", arm="rejoin",
                            per={"R2": ["--join", "admit"], "R3": [],
                                 "R1": ["--join", "candidate", "--initial-gap", "1.8", "--seed", str(k)]},
                            note=REJOIN_NOTE + LIDAR_NOTE, sil_world={"gaps": (0.90, 1.80), "names": ("R2", "R3", "R1")},
                            expect={"R1": dict(event="JOIN_ADMITTED"), "R2": dict(event="JOIN_ACK")}))
    elif n == "COMBINED":
        # 2026-12-21 Group C scenario 3 (simulation study: chrono_eleven_combined.py, CHRONO-11: degradation -> leader
        # loss -> rejoin -> lift fault in one run). The rovers cannot overtake, so the rejoin is the separate REJOIN run
        # (scenario 2 part 2); this run chains the rest on one lane: followers hear everything 0.05 s late (degraded
        # link), R1 goes silent at 6 s -> R2 promoted (election), R3 lifted by hand at ~9 s -> R3 LIFT_FAULT STOP.
        # Expected: R1 DONE (drives on, silent), R2 DONE as the promoted leader, R3 STOP LIFT_FAULT.
        # Controller as ELECT (baseline CACC h0 0.5 s; adaptive / envelope / fallback off).
        base = D + ["--profile", "cruise", "--strategy", "baseline", "--election", "on", "--lift-monitor", "on"] \
            + LAYERS_OFF
        for k in S[:3]:
            runs.append(_platoon(f"combined_s{k}", base, leader=["--v2v-mute", "6,0"],
                                 followers=["--inject-delay", "0.05", "--seed", str(k)], stage="COMBINED",
                                 cond="combined", arm="combined", sil_world={"lift": ("R3", 9.0)},
                                 note=LINEUP + LIDAR_NOTE + COMBINED_NOTE,
                                 expect={"R2": dict(event="ELECTION_PROMOTE"),
                                         "R3": dict(outcome="STOP", reason="LIFT_FAULT")}))
    elif n == "ROAD":
        # 2026-12-21 Group C road events (simulation study M10: autonomy_layer.py / rule_reasoner.py /
        # chrono_autonomy_scenario.py; rover_lab/road_events.py). Leader-only policy, the same safety layer for both:
        #   rule     : stop at the line (1.5 m) and dwell 2 s, 0.12 m/s in the zone (2-3 m), stop 0.75 m before the box
        #   scripted : the current leader (no awareness); the safety floor stops it at the box. SIL 2026-12-21: it
        #              stalls in CAUTION at ~0.58 m (PWM x 0.4 with the 15-PWM ramp limit settles at ~10 PWM = the
        #              deadband) and is not latched; the run ends at the profile time limit (--duration 30) as DONE.
        # Leader drives up to 4.0 m (the box at 3.5 m ends both runs). Followers: baseline CACC, layers off (as ELECT).
        base = ["--distance", "4.0", "--duration", "30", "--profile", "cruise", "--strategy", "baseline"] + LAYERS_OFF
        for k in S[:3]:
            for pol in ("rule", "scripted"):
                exp = {"R1": dict(event="ROAD_OBSTACLE_STOP")} if pol == "rule" else {}
                runs.append(_platoon(f"road_{pol}_s{k}", base, leader=["--road-events", pol], stage="ROAD", cond=pol,
                                     arm=pol, note=LINEUP + LIDAR_NOTE + ROAD_NOTE, sil_world={"wall": 3.5}, expect=exp))
    else:
        raise ValueError(f"unknown plan {name!r}; plans: {', '.join(PLANS)}")
    return runs


PLANS = ["SMOKE", "C5", "T1", "T2", "T0SAFE", "T10", "P5", "P6", "P7", "P8", "T5N", "T6", "T8", "P9", "P9NL",
         "P9NLX", "F1", "W2", "ELECT", "LIFT", "JOIN", "REJOIN", "ROAD", "COMBINED"]
# P9NLX: the cells flagged ADD SEEDS by seed_check after seeds 1-3 (2026-12-04). event/deg is ALL STOPPED (F1) and
# baseline/nom, dmpc/nom are OK, so they get no extra seeds.
P9NLX_SEEDS = (4, 5)
P9NLX_CELLS = frozenset({
    ("baseline", "deg"), ("consensus", "nom"), ("consensus", "deg"), ("dmpc", "deg"), ("event", "nom"),
    ("ftc", "nom"), ("ftc", "deg"), ("marl", "nom"), ("marl", "deg"), ("sscacc", "nom"), ("sscacc", "deg")})


def describe() -> str:
    lines = []
    for p in PLANS:
        try:
            rs = plan(p)
            lines.append(f"{p:7s} {len(rs):4d} runs   e.g. {rs[0].run_id}")
        except Exception as e:                      # pragma: no cover
            lines.append(f"{p:7s} ERROR {e}")
    return "\n".join(lines)


# ------------------------------------------------------------------------------------- 2026-12-07: grouping and order
_SEED_RX = re.compile(r"_[sr](\d+)$")


def seed_of(run) -> Optional[int]:
    """Seed (or repeat) number at the end of the run id (_s3 / _r3), None if there is none."""
    m = _SEED_RX.search(run.run_id if isinstance(run, Run) else str(run))
    return int(m.group(1)) if m else None


def cell_of(run: Run) -> Tuple[str, str]:
    """(arm, condition): the cell whose seeds are repeats of each other."""
    return run.arm or run.run_id.rsplit("_", 1)[0], run.cond


def arms_of(runs: Sequence[Run]) -> List[str]:
    out: List[str] = []
    for r in runs:
        if r.arm not in out:
            out.append(r.arm)
    return out


def arm_position(arm: str, seed: Optional[int], arms: Sequence[str]) -> int:
    """Counterbalanced order of the arms inside one seed round, so no arm always runs on the emptiest battery:
    seed 1 listed order, seed 2 reversed, seed 3 rotated by half, then the cycle repeats (4 = 1, 5 = 2, ...).
    For the seven P9NL strategies this is exactly the order used since 2026-12-02 (rotation by 3)."""
    n = len(arms)
    if arm not in arms:
        return n
    i = list(arms).index(arm)
    if n <= 1 or not seed:
        return i
    variant = (seed - 1) % 3
    if variant == 1:
        return n - 1 - i
    if variant == 2:
        return (i - n // 2) % n
    return i


def ordered(runs: Sequence[Run]) -> List[Run]:
    """Platoon plans: seed rounds in turn; inside a round the counterbalanced arm order; conditions in plan order.
    Single-rover (bench / solo) plans keep the plan order, so one rover finishes its runs before the next is placed."""
    if all(len(r.rovers) == 1 for r in runs):
        return list(runs)
    arms = arms_of(runs)
    conds: List[str] = []
    for r in runs:
        if r.cond not in conds:
            conds.append(r.cond)

    def key(r: Run):
        s = seed_of(r) or 0
        if r.stage == "W2" and r.arm in W2_LATIN.get(s, ()):        # 2026-12-14: pre-registered Latin square
            return s, W2_LATIN[s].index(r.arm), conds.index(r.cond), r.run_id
        return s, arm_position(r.arm, s, arms), conds.index(r.cond), r.run_id
    return sorted(runs, key=key)


# W2 run order, pre-registered 2026-12-10 (amendment, PLATOON-X_RESULTS_LOG.md): every arm once in every position.
W2_LATIN = {1: ("hstep", "hrate", "hfixed"), 2: ("hrate", "hfixed", "hstep"), 3: ("hfixed", "hstep", "hrate")}
