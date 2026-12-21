"""
seed_check.py - per-cell repeat statistics for a campaign plan (P9NL by default), with the extra-runs rule.

    python laptop/seed_check.py                       all P9NL runs in lab_logs/ (seeds 1-10)
    python laptop/seed_check.py --plan P6             any plan of laptop/campaigns.py
    python laptop/seed_check.py --window              the same, on the window metric (see gap_metrics.py)
    python laptop/seed_check.py --stage p9nl          (old form: run-id prefix = plan name)

Cell = (arm, condition) of the plan (P9NL: strategy x nom / deg; P6: aon_con ... x d100l5 / d200k2). Metric = follower
RMS spacing error on the V2V/odometry gap (gap_metrics.py, the simulation's definition), for R2 and R3. Only runs whose
rovers all ended DONE are averaged.

Rule agreed 2026-12-02 (3 seeds per cell, more when the variation is high):
  n < 3                                                        -> "NEED n=3"
  95 % CI half-width (t-distribution) > ABS_TOL m or > REL_TOL x mean (R2 or R3)  -> "ADD SEEDS" (4-5, then up to 10)
  otherwise                                                    -> "OK"
Overlap (information): for each condition, the arms whose R2 or R3 CI overlaps this cell's CI are listed.
Overlap alone does not trigger more seeds - two genuinely equal controllers always overlap, however many runs.

2026-12-07: run states (run_state). A safety STOP caused by the controller or the link (V2V_TIMEOUT, LIDAR_STOP, ...) is a
RESULT: it is counted as a stopped seed and never repeated until a run "succeeds". A start-gate failure, an abort, an
operator stop (E-stop, controlled STOP, heartbeat) or a hardware / setup stop (low battery, ESP32 or LiDAR stale, loop
overrun, no LiDAR return) is INVALID: it is not counted and the run must be repeated. Before, every non-DONE run counted
as a stopped seed.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import statistics as st
import sys
from typing import Callable, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import gap_metrics as GM  # noqa: E402

ABS_TOL = 0.010
REL_TOL = 0.25
MIN_N = 3
# two-sided 95 % t quantiles, keyed by the number of runs n (degrees of freedom n - 1)
T95 = {2: 12.706, 3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571, 7: 2.447, 8: 2.365, 9: 2.306, 10: 2.262}
FOLLOWERS = ("R2", "R3")
ROVERS = ("R1", "R2", "R3")
# stop reasons that say nothing about the controller: the run is repeated (2026-12-07)
INVALID_PREFIXES = ("OPERATOR_", "REQUESTED_STOP", "KEYBOARD_INTERRUPT", "EXCEPTION", "START_GATE", "NO_START",
                    "LOW_BATTERY", "BATTERY_TELEMETRY", "ESP32_TELEMETRY_STALE", "CONTROL_LOOP_OVERRUN",
                    "LIDAR_MISSING_OR_STALE", "LIDAR_NO_VALID", "RUN_DURATION_EXCEEDED", "IMU_TILT", "TILT")


def _summary(base: str, r: str) -> Optional[dict]:
    p = f"{base}_{r}_summary.json"
    if not os.path.exists(p):
        return None
    try:
        with open(p, encoding="utf-8") as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def done(base: str, rovers=ROVERS) -> bool:
    for r in rovers:
        s = _summary(base, r)
        if s is None or s.get("outcome") != "DONE":
            return False
    return True


def _core(reason: str) -> str:
    reason = str(reason or "")
    return reason.split("FAULT_LATCHED: ", 1)[1] if reason.startswith("FAULT_LATCHED: ") else reason


def invalid_reason(reason: str) -> bool:
    return _core(reason).startswith(INVALID_PREFIXES)


def run_state(base: str, rovers=ROVERS, check: Optional[Callable] = None) -> str:
    """'' (not run), 'INCOMPLETE' (summaries missing: pull the logs), 'DONE', 'AS EXPECTED' (the plan expects these
    STOPs, e.g. P8 without fallback, T10), 'STOP' (an unexpected safety stop of the controller / link: a result),
    'CHECK' (all DONE but not as the plan expects, e.g. a LiDAR gap <= 0.35 m), 'INVALID' (gate failure, abort,
    operator or hardware stop: repeat). check = Run.check of the plan, if known."""
    sums = {r: _summary(base, r) for r in rovers}
    if not any(sums.values()):
        return ""
    if not all(sums.values()):
        return "INCOMPLETE"
    all_done = all(s.get("outcome") == "DONE" for s in sums.values())
    problems = check(sums) if check else [r for r, s in sums.items() if s.get("outcome") != "DONE"]
    if not problems:
        return "DONE" if all_done else "AS EXPECTED"
    for s in sums.values():
        if s.get("outcome") not in ("DONE", "STOP") or (s.get("outcome") == "STOP" and invalid_reason(s.get("reason"))):
            return "INVALID"
    return "CHECK" if all_done else "STOP"


def stop_reason(base: str, rovers=ROVERS) -> str:
    for r in rovers:
        s = _summary(base, r) or {}
        if s.get("outcome") != "DONE":
            return f"{r} {s.get('reason')}"
    return "?"


def ci_half(vals: list[float]) -> Optional[float]:
    n = len(vals)
    if n < 2:
        return None
    return T95.get(n, 1.96) * st.stdev(vals) / math.sqrt(n)


def summarise(cells: dict[tuple[str, str], dict], abs_tol: float = ABS_TOL, rel_tol: float = REL_TOL) -> list[dict]:
    """cells[(arm, cond)] = {'seeds': [...], 'R2': [rms...], 'R3': [rms...], 'stops': [(seed, why)]} -> one row each."""
    rows = []
    for (strat, cond), c in sorted(cells.items()):
        row = dict(strategy=strat, cond=cond, n=len(c["seeds"]), seeds=sorted(c["seeds"]))
        wide = False
        for r in FOLLOWERS:
            vals = [v for v in c[r] if v is not None]
            mean = st.mean(vals) if vals else None
            h = ci_half(vals)
            row[f"{r}_mean"], row[f"{r}_ci"], row[f"{r}_n"] = mean, h, len(vals)
            if h is not None and mean is not None and (h > abs_tol or h > rel_tol * mean):
                wide = True
        stops = c.get("stops") or []
        row["stops"] = stops
        total = row["n"] + len({s for s, _ in stops})          # a stopped seed counts as a completed repeat
        if total < MIN_N:
            row["verdict"] = f"NEED n={MIN_N}"
        elif row["n"] == 0:
            row["verdict"] = "ALL STOPPED"                     # nothing to average; the stop rate is the result
        elif row["n"] < 2:
            row["verdict"] = "OK (stops)"                      # too few completed runs for a CI
        else:
            row["verdict"] = "ADD SEEDS" if wide else "OK"
        if stops:   # safety stops are results: report them, never re-run until a run "succeeds"
            row["verdict"] += f"; STOPPED {len({s for s, _ in stops})}/{total} seeds"
        rows.append(row)
    for row in rows:
        row["overlaps"] = sorted({o["strategy"] for o in rows if o is not row and o["cond"] == row["cond"]
                                  and any(_overlap(row, o, r) for r in FOLLOWERS)})
    return rows


def _overlap(a: dict, b: dict, r: str) -> bool:
    ma, ha, mb, hb = a[f"{r}_mean"], a[f"{r}_ci"], b[f"{r}_mean"], b[f"{r}_ci"]
    if None in (ma, ha, mb, hb):
        return False
    return abs(ma - mb) <= ha + hb


def gm_rms(base: str, r: str, key: str = "v2v_odo") -> Optional[float]:
    return GM.follower(base, r)[key]["rms"]


def collect_runs(logs: str, runs, metric: Optional[Callable] = None) -> dict[tuple[str, str], dict]:
    """Cells of a plan's runs (campaigns.Run objects). metric(base, rover) -> RMS (default: gap_metrics v2v_odo)."""
    import campaigns as CP
    metric = metric or gm_rms
    cells: dict[tuple[str, str], dict] = {}
    for run in runs:
        base = os.path.join(logs, run.run_id)
        state = run_state(base, run.rovers, run.check)
        if state in ("", "INVALID", "INCOMPLETE"):
            continue                                           # not run yet, or to be repeated
        cell = cells.setdefault(CP.cell_of(run), {"seeds": [], "R2": [], "R3": [], "stops": []})
        seed = CP.seed_of(run) or 0
        if state in ("DONE", "CHECK"):                          # every rover finished: averaged
            cell["seeds"].append(seed)
            for r in FOLLOWERS:
                cell[r].append(metric(base, r) if r in run.rovers else None)
        else:                                                  # STOP / AS EXPECTED with stops: a result, not averaged
            cell["stops"].append((seed, stop_reason(base, run.rovers)))
    return cells


def collect(logs: str, stage: str) -> dict[tuple[str, str], dict]:
    """Old interface (run-id prefix); kept for scripts that call it. Uses the same run states as collect_runs."""
    rx = re.compile(rf"^{stage}_(?P<strat>[a-z]+)_(?P<cond>[a-z]+)_s(?P<seed>\d+)_R2\.csv$")
    cells: dict[tuple[str, str], dict] = {}
    for path in sorted(glob.glob(os.path.join(logs, f"{stage}_*_R2.csv"))):
        m = rx.match(os.path.basename(path))
        if not m:
            continue
        base = path[: -len("_R2.csv")]
        state = run_state(base)
        if state in ("", "INVALID", "INCOMPLETE"):
            continue
        cell = cells.setdefault((m["strat"], m["cond"]), {"seeds": [], "R2": [], "R3": [], "stops": []})
        if state != "DONE":
            cell["stops"].append((int(m["seed"]), stop_reason(base)))
            continue
        cell["seeds"].append(int(m["seed"]))
        for r in FOLLOWERS:
            cell[r].append(gm_rms(base, r))
    return cells


def _f(x) -> str:
    return f"{x:.3f}" if isinstance(x, (int, float)) else "-"


def main() -> None:
    import campaigns as CP
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", default=None, help="plan of laptop/campaigns.py (default P9NL)")
    ap.add_argument("--stage", default=None, help="old form: run-id prefix, e.g. p9nl (= --plan P9NL)")
    ap.add_argument("--window", action="store_true", help="use the window metric (gap_metrics v2v_odo_win)")
    ap.add_argument("--abs-tol", type=float, default=ABS_TOL, help="rule: CI half-width limit in m (agreed 0.010)")
    ap.add_argument("--rel-tol", type=float, default=REL_TOL, help="rule: CI half-width limit / mean (agreed 0.25)")
    ap.add_argument("--logs", default=os.path.join(KIT, "lab_logs"))
    a = ap.parse_args()
    name = (a.plan or a.stage or "P9NL").upper()
    runs = CP.plan(name, seeds=list(range(1, 11)))
    key = "v2v_odo_win" if a.window else "v2v_odo"
    rows = summarise(collect_runs(a.logs, runs, metric=lambda b, r: gm_rms(b, r, key)), a.abs_tol, a.rel_tol)
    print(f"\nPlan {name}, metric {key}. Rule: n >= {MIN_N}; 95 % CI half-width <= {a.abs_tol * 100:.1f} cm and "
          f"<= {a.rel_tol:.0%} of the mean\n")
    print(f"{'arm':10s} {'cond':6s} {'n':>2s}  {'R2 mean':>8s} {'+-CI':>7s}  {'R3 mean':>8s} {'+-CI':>7s}  "
          f"verdict     overlaps (same cond)")
    for r in rows:
        print(f"{r['strategy']:10s} {r['cond']:6s} {r['n']:2d}  {_f(r['R2_mean']):>8s} {_f(r['R2_ci']):>7s}  "
              f"{_f(r['R3_mean']):>8s} {_f(r['R3_ci']):>7s}  {r['verdict']:10s}  {', '.join(r['overlaps']) or '-'}"
              f"   seeds {r['seeds']}")


if __name__ == "__main__":
    main()
