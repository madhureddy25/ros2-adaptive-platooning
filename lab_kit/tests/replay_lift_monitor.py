#!/usr/bin/env python3
"""
replay_lift_monitor.py - replay the lift-fault monitor (rover_lab/fault_monitor.py) over REAL rover logs, offline.

For every platoon run in a log folder, each follower (R2 behind R1, R3 behind R2) is replayed in its RUN phase:
wheel odometry = its own `x`; body position = the predecessor's logged `x` (interpolated at the same synchronised
time `t`) - its LiDAR clear gap; no estimate when the LiDAR is invalid or pred_age > 0.30 s. Reports false latches
(runs without a lift must have none) and the closest |body| / wheel ratio (latch threshold 0.25).
Use it on new logs before trusting the monitor, and on 9A runs to see the latch time offline.

    python tests/replay_lift_monitor.py <lab_logs folder>            (exit 1 if any run latches)
    python tests/replay_lift_monitor.py <folder> --expect-lift <run_id> ...   (those runs SHOULD latch)

2026-12-21, on platoonx_repo/lab_kit/lab_logs (217 runs): 257 follower rover-runs with evaluable windows (307
replayed), 24,943 windows, 0 latches, closest ratio 0.538. The leader is not replayed: its forward LiDAR sees side
objects, not a static wall (a leader version gave 46 false latches in 178 leader rover-runs).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import glob
import os
import re
import sys

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

from rover_lab.fault_monitor import LiftMonitor  # noqa: E402


def _rows(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(line for line in fh if not line.startswith("#")))


def _f(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def replay_follower(rows_me, rows_ahead):
    """Returns (latch t_run or None, reason, min ratio, windows evaluated)."""
    run = [r for r in rows_me if str(r.get("phase", "")).startswith("RUN")]
    pred = sorted((_f(r.get("t")), _f(r.get("x"))) for r in rows_ahead
                  if _f(r.get("t")) is not None and _f(r.get("x")) is not None)
    pt = [a for a, _ in pred]
    if len(run) < 20 or len(pred) < 2:
        return None, "", None, 0
    t0 = _f(run[0]["t"])
    mon, rmin, n, latch = LiftMonitor(), None, 0, None
    for r in run:
        t, x, gap, pa = _f(r.get("t")), _f(r.get("x")), _f(r.get("lidar_gap")), _f(r.get("pred_age"))
        if t is None or x is None:
            continue
        body = None
        i = bisect.bisect_left(pt, t)
        if r.get("lidar_valid") == "1" and gap is not None and pa is not None and pa <= 0.30 and 0 < i < len(pt):
            (ta, xa), (tb, xb) = pred[i - 1], pred[i]
            body = (xa + (xb - xa) * (t - ta) / (tb - ta) if tb > ta else xa) - gap
        if mon.update(t, x, body) and latch is None:
            latch = round(t - t0, 2)
        if mon.ratio is not None:
            n += 1
            rmin = mon.ratio if rmin is None else min(rmin, mon.ratio)
    return latch, mon.reason, rmin, n


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("logs")
    ap.add_argument("--expect-lift", nargs="*", default=[], help="run ids that contain a real lift (must latch)")
    a = ap.parse_args(argv)
    runs = sorted({re.sub(r"_R[123]\.csv$", "", os.path.basename(p))
                   for p in glob.glob(os.path.join(a.logs, "*_R[123].csv"))})
    n_rr = n_win = 0
    bad, missed, closest = [], [], []
    for run in runs:
        for me, ahead in (("R2", "R1"), ("R3", "R2")):
            pm, pa = (os.path.join(a.logs, f"{run}_{r}.csv") for r in (me, ahead))
            if not (os.path.exists(pm) and os.path.exists(pa)):
                continue
            rows_me = _rows(pm)
            if not rows_me or rows_me[0].get("role") != "follower":
                continue
            latch, reason, rmin, n = replay_follower(rows_me, _rows(pa))
            if n == 0:
                continue
            n_rr += 1
            n_win += n
            if rmin is not None:
                closest.append((round(rmin, 3), run, me))
            if run in a.expect_lift:
                if latch is None and me == "R2":
                    missed.append(run)
                elif latch is not None:
                    print(f"lift run {run} {me}: latched at t_run {latch} s - {reason}")
            elif latch is not None:
                bad.append((run, me, latch, reason))
    closest.sort()
    print(f"{len(runs)} runs, {n_rr} follower rover-runs, {n_win} windows evaluated; false latches {len(bad)}; "
          f"closest ratio {closest[0] if closest else None} (latch threshold 0.25)")
    for b in bad:
        print("  FALSE LATCH", b)
    for m in missed:
        print("  LIFT NOT LATCHED", m)
    return 1 if (bad or missed) else 0


if __name__ == "__main__":
    sys.exit(main())
