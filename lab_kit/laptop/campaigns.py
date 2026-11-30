"""
campaigns.py - every hardware run of the week as data. The lab orchestrator and the SIL harness run the SAME Run
objects, so what was verified in simulation is exactly what runs on the rovers.

Plans (python laptop/orchestrator.py plans  lists them with their run counts):
  calibration / single rover:  C5 (PWM map)  T1 (actuator lag)  T2 (braking)  T0SAFE (safety faults, wheels clear)
                               T10 (E-stop latency + operator-link loss, wheels clear)
  platoon:  SMOKE  P5 (CTH/CACC baseline)  P6 (2x2 adaptive x compensation)  P7 (envelope, delay ramp)
            P8 (ACC fallback, blackout + brake)  T5N (nominal, no false switch)  T6 (string stability)
            T8 (V2V data faults)  P9 (six controllers + sscacc x nominal / degraded / blackout)
  T3 / P5b (native link) is not a rover_main run: orchestrator.py probe.
Run ids: <plan>_<arm>_<cond>_s<seed>; files <run_id>_<R1|R2|R3>.csv on the rovers and in the laptop log folder.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

ROVERS3 = ["R1", "R2", "R3"]
STRATEGIES = ["baseline", "event", "dmpc", "consensus", "ftc", "marl", "sscacc"]
DEFAULT_SEEDS = [1, 2, 3, 4, 5]
LANE_M = 3.0          # leader travel (m); P4 Stage 4 used 3.0 m. Override: --distance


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
FLOOR = "{r} alone on the floor at the lane start, 4 m clear ahead (the LiDAR must see something ahead, e.g. a wall)."
STAND = "{r} on the stand, WHEELS CLEAR of the floor; a box about 1 m in front of the LiDAR."
LINEUP = "R1, R2, R3 coaxial at the lane start, gaps 0.90 m (bumper to bumper), lane clear for the leader."


def plan(name: str, seeds: Optional[Sequence[int]] = None, rovers: Sequence[str] = ROVERS3,
         distance: Optional[float] = None) -> List[Run]:
    n = name.upper()
    S = list(seeds) if seeds else list(DEFAULT_SEEDS)
    D = ["--distance", str(distance if distance is not None else LANE_M)]
    runs: List[Run] = []
    if n == "SMOKE":
        runs.append(_platoon("smoke_baseline_cruise_s1", D + ["--profile", "cruise", "--strategy", "baseline"],
                             stage="SMOKE", note=LINEUP))
    elif n == "C5":
        for r in rovers:
            for k in (1, 2):
                runs.append(_solo(f"c5_{r}_pwmsteps_r{k}", r, D + ["--profile", "pwmsteps", "--distance", "3.5"],
                                  stage="C5", cond="pwmsteps", note=FLOOR.format(r=r)))
                runs.append(_solo(f"c5_{r}_breakaway_r{k}", r, D + ["--profile", "breakaway"], stage="C5",
                                  cond="breakaway", note=FLOOR.format(r=r)))
    elif n == "T1":
        for r in rovers:
            for k in range(1, 9):
                runs.append(_solo(f"t1_{r}_steps_s{k}", r, ["--distance", "3.5", "--profile", "asteps", "--seed",
                                                             str(k), "--duration", "40"],
                                  stage="T1", cond="asteps", note=FLOOR.format(r=r)))
    elif n == "T2":
        for r in rovers:
            for k in range(1, 6):
                runs.append(_solo(f"t2a_{r}_cmd_r{k}", r, D + ["--profile", "brake", "--v-cruise", "0.20",
                                                               "--brake-at", "6", "--brake-decel", "-0.60"],
                                  stage="T2", cond="commanded", note=FLOOR.format(r=r)))
                runs.append(_solo(f"t2b_{r}_cut_r{k}", r, D + ["--profile", "cutstop", "--v-cruise", "0.20",
                                                               "--brake-at", "6"],
                                  stage="T2", cond="pwmcut", note=FLOOR.format(r=r)))
    elif n == "T0SAFE":
        for r in rovers:
            for fault, reason in (("lidar_freeze", "LIDAR_MISSING_OR_STALE"), ("esp_freeze", "ESP32_TELEMETRY_STALE"),
                                  ("loop_stall", "CONTROL_LOOP_OVERRUN"), ("battery_low", "LOW_BATTERY")):
                runs.append(_solo(f"t0_{r}_{fault}", r, ["--profile", "hold", "--hold-pwm", "40", "--duration", "10",
                                                         "--sw-fault", f"{fault}@3", "--heartbeat", "off",
                                                         "--autostart", "2"],
                                  stage="T0", cond=fault, note=STAND.format(r=r), heartbeat=False,
                                  expect={r: dict(outcome="STOP", reason=reason)}))
    elif n == "T10":
        for r in rovers:
            for k in range(1, 6):
                runs.append(_solo(f"t10_{r}_estop_r{k}", r, ["--profile", "hold", "--hold-pwm", "40", "--duration",
                                                             "15", "--lidar-required", "off"],
                                  stage="T10", cond="estop", note=STAND.format(r=r), operator=dict(estop_at=4.0),
                                  expect={r: dict(outcome="STOP", reason="OPERATOR_ESTOP")}))
            runs.append(_solo(f"t10_{r}_hbloss_r1", r, ["--profile", "hold", "--hold-pwm", "40", "--duration", "15",
                                                        "--lidar-required", "off"],
                              stage="T10", cond="hbloss", note=STAND.format(r=r), operator=dict(hb_stop_at=4.0),
                              expect={r: dict(outcome="STOP", reason="OPERATOR_LINK_LOST")}))
    elif n == "P5":
        base = D + ["--strategy", "baseline", "--h0", "0.5"] + LAYERS_OFF
        for k in S[:2]:
            runs.append(_platoon(f"p5_baseline_cruise_s{k}", base + ["--profile", "cruise"], stage="P5", cond="cruise",
                                 note=LINEUP))
        for k in S[:3]:
            runs.append(_platoon(f"p5_baseline_dip_s{k}", base + ["--profile", "dip"], stage="P5", cond="dip",
                                 note=LINEUP))
    elif n == "P6":
        conds = {"d100l5": ["--inject-delay", "0.1", "--inject-loss", "0.05"],
                 "d200k2": ["--inject-delay", "0.2", "--inject-keep-every", "2"]}
        for cond, inj in conds.items():
            for k in S:
                for ad in ("off", "on"):
                    for dc in ("off", "on"):
                        runs.append(_platoon(f"p6_a{ad}_c{dc}_{cond}_s{k}",
                                             D + ["--profile", "dip", "--strategy", "baseline", "--adaptive", ad,
                                                  "--comp", dc, "--envelope", "off", "--fallback", "off"],
                                             followers=inj + ["--seed", str(k)], stage="P6", cond=cond, note=LINEUP))
    elif n == "P7":
        for k in S[:3]:
            runs.append(_platoon(f"p7_envelope_ramp_s{k}", D + ["--profile", "cruise"],
                                 followers=["--inject-schedule", "0:0,4:0.10,8:0.20,11:0.30,14:0.30,16:0",
                                            "--seed", str(k)], stage="P7", cond="ramp", note=LINEUP))
    elif n == "P8":
        for bo in ("1.5", "2.5"):
            for fb in ("on", "off"):
                for k in S:
                    exp = {} if fb == "on" else {r: dict(outcome="STOP", reason="V2V_TIMEOUT") for r in ("R2", "R3")}
                    runs.append(_platoon(f"p8_fb{fb}_bo{bo.replace('.', '')}_s{k}",
                                         D + ["--profile", "blackout-brake", "--brake-at", "8.5", "--brake-decel",
                                              "-0.30", "--fallback", fb],
                                         followers=["--inject-blackout", f"8.0,{bo}", "--seed", str(k)],
                                         stage="P8", cond=f"bo{bo}", note=LINEUP, expect=exp))
    elif n == "T5N":
        for k in S:
            runs.append(_platoon(f"t5n_nominal_cruise_s{k}", D + ["--profile", "cruise"], stage="T5", cond="nominal",
                                 note=LINEUP))
    elif n == "T6":
        for strat in ("sscacc", "baseline"):
            for k in S:
                runs.append(_platoon(f"t6_{strat}_dip_s{k}", D + ["--profile", "dip", "--strategy", strat],
                                     stage="T6", cond="dip", note=LINEUP))
    elif n == "T8":
        for f, size in (("pos", "0.5"), ("vel", "0.15")):
            for k in S[:3]:
                runs.append(_platoon(f"t8_{f}_cruise_s{k}", D + ["--profile", "cruise"],
                                     leader=["--fault", f, "--fault-start", "6", "--fault-len", "6", "--fault-size",
                                             size], stage="T8", cond=f, note=LINEUP))
    elif n == "P9":
        conds = {"nom": [], "deg": ["--inject-delay", "0.1", "--inject-loss", "0.05"],
                 "bo": ["--inject-blackout", "6.0,2.5"]}
        for cond, inj in conds.items():
            for k in S:
                for strat in STRATEGIES:
                    runs.append(_platoon(f"p9_{strat}_{cond}_s{k}", D + ["--profile", "dip", "--strategy", strat],
                                         followers=inj + ["--seed", str(k)], stage="P9", cond=cond, note=LINEUP))
    else:
        raise ValueError(f"unknown plan {name!r}; plans: {', '.join(PLANS)}")
    return runs


PLANS = ["SMOKE", "C5", "T1", "T2", "T0SAFE", "T10", "P5", "P6", "P7", "P8", "T5N", "T6", "T8", "P9"]


def describe() -> str:
    lines = []
    for p in PLANS:
        try:
            rs = plan(p)
            lines.append(f"{p:7s} {len(rs):4d} runs   e.g. {rs[0].run_id}")
        except Exception as e:                      # pragma: no cover
            lines.append(f"{p:7s} ERROR {e}")
    return "\n".join(lines)
