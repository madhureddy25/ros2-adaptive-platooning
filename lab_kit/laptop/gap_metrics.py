"""
gap_metrics.py - follower spacing metrics with three gap sources, for runs where the LiDAR is ground truth.

    python laptop/gap_metrics.py lab_logs/p9nl_dmpc_nom_s1        (run base, without _R?.csv)

For R2 and R3 it prints the error to the spacing target d0 + h*v using:
  lidar_raw   the logged LiDAR clear gap (what analyze_runs.py uses)
  lidar_clean the same with single-scan outliers removed (|gap - median of 5 neighbours| > SPIKE_M)
  v2v_odo     predecessor odometry x (from its own log, linearly interpolated to the follower's sample time on the
              common clock - every log's t is on R1's clock) minus own x: the simulation's gap
Target d0 + h*v with d0 from the run's meta file and h the logged platoon time gap - the same reference as the
simulation benchmark (chrono_multistrategy.py: gaperr = gap - (STANDSTILL + h_log*v)) for every strategy.
Only samples while the follower moves (v > V_MOVING) are scored.

2026-12-07 (additive; the existing numbers are unchanged): v2v_odo_win = the same error and gap inside a WINDOW from
SETTLE_S after the leader's START to the start of the leader's final stop (phase RUN:stop). The simulation benchmark
scores after the launch (chrono_multistrategy.py: t >= 20 s of a 64 s run); on the 3 m lane the whole-run numbers also
contain the launch and the final close-up, and the whole-run minimum gap is the 0.90 m start / end gap in nearly every
run (it cannot show the margin a controller keeps in the dip). Use the window numbers for P6 / W2.
"""
from __future__ import annotations

import bisect
import csv
import json
import math
import os
import statistics as st
import sys
from typing import Optional

D0_DEFAULT = 0.90
SPIKE_M = 0.15
MAX_INTERP_GAP_S = 0.25          # do not interpolate across a hole in the predecessor log longer than this
V_MOVING = 0.02
PRED = {"R2": "R1", "R3": "R2"}
SETTLE_S = 4.0                   # window start after the leader's START: launch (ramp 2.2 s + lag) is over


def load(path: str) -> list[dict]:
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def fnum(x: str) -> Optional[float]:
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def despike(vals: list[Optional[float]]) -> list[Optional[float]]:
    out = []
    for i, v in enumerate(vals):
        win = [w for w in vals[max(0, i - 2):i + 3] if w is not None]
        out.append(v if v is not None and len(win) >= 3 and abs(v - st.median(win)) <= SPIKE_M else None)
    return out


def stats(errs: list[float], gaps: list[float]) -> dict:
    if not errs:
        return dict(n=0, rms=None, mean=None, max_abs=None, min_gap=None)
    return dict(n=len(errs), rms=math.sqrt(st.mean(e * e for e in errs)), mean=st.mean(errs),
                max_abs=max(abs(e) for e in errs), min_gap=min(gaps))


def run_d0(base: str, r: str) -> float:
    try:
        with open(f"{base}_{r}_meta.json", encoding="utf-8") as fh:
            meta = json.load(fh)
        return float((meta.get("spec") or {}).get("d0") or (meta.get("params") or {}).get("d0") or D0_DEFAULT)
    except (OSError, ValueError, TypeError):
        return D0_DEFAULT


def interp_x(pt: list[float], px: list[Optional[float]], t: float) -> Optional[float]:
    """Predecessor position at time t, linear between the two log samples around t (None outside / across holes)."""
    j = bisect.bisect_left(pt, t)
    if j < len(pt) and pt[j] == t:
        return px[j]
    if j == 0 or j >= len(pt):
        return None
    t0, t1, x0, x1 = pt[j - 1], pt[j], px[j - 1], px[j]
    if x0 is None or x1 is None or t1 - t0 > MAX_INTERP_GAP_S or t1 <= t0:
        return None
    return x0 + (x1 - x0) * (t - t0) / (t1 - t0)


def leader_window(base: str) -> Optional[tuple]:
    """(t_start, t_end, t_run0) on the log clock: SETTLE_S after the leader's first RUN row to the start of its final
    stop (first RUN:stop row), else its last RUN row. None without a leader log."""
    p = f"{base}_R1.csv"
    if not os.path.exists(p):
        return None
    rows = [x for x in load(p) if str(x.get("phase", "")).startswith("RUN")]
    if not rows:
        return None
    t0 = float(rows[0]["t"])
    t_end = next((float(x["t"]) for x in rows if str(x["phase"]).endswith(":stop")), float(rows[-1]["t"]))
    return t0 + SETTLE_S, t_end, t0


def follower(base: str, r: str) -> dict:
    me, pr = load(f"{base}_{r}.csv"), load(f"{base}_{PRED[r]}.csv")
    pt = [float(x["t"]) for x in pr]
    px = [fnum(x["x"]) for x in pr]
    d0 = run_d0(base, r)
    raw = [fnum(x["lidar_gap"]) if x.get("lidar_valid") in ("1", "True", "true") else None for x in me]
    clean = despike(raw)
    res: dict[str, tuple[list[float], list[float]]] = {k: ([], []) for k in ("lidar_raw", "lidar_clean", "v2v_odo",
                                                                             "v2v_odo_win")}
    win = leader_window(base)
    modes: dict[str, int] = {}
    for x, g_raw, g_cln in zip(me, raw, clean):
        modes[x["mode"]] = modes.get(x["mode"], 0) + 1
        v, h, xe = fnum(x["v"]), fnum(x["h"]), fnum(x["x"])
        if v is None or h is None or v <= V_MOVING:
            continue
        target = d0 + h * v
        xp = interp_x(pt, px, float(x["t"]))
        g_v2v = (xp - xe) if (xp is not None and xe is not None) else None
        for key, g in (("lidar_raw", g_raw), ("lidar_clean", g_cln), ("v2v_odo", g_v2v)):
            if g is not None:
                res[key][0].append(g - target)
                res[key][1].append(g)
        if g_v2v is not None and win is not None and win[0] <= float(x["t"]) <= win[1]:
            res["v2v_odo_win"][0].append(g_v2v - target)
            res["v2v_odo_win"][1].append(g_v2v)
    out = {k: stats(*v) for k, v in res.items()}
    out["window_s"] = ([round(win[0] - win[2], 2), round(win[1] - win[2], 2)] if win is not None else None)
    out["d0"] = d0
    out["spikes_removed"] = sum(1 for a, b in zip(raw, clean) if a is not None and b is None)
    out["mode_share_pct"] = {m: round(100 * n / len(me), 1) for m, n in modes.items()}
    return out


def main() -> None:
    base = sys.argv[1]
    report = {r: follower(base, r) for r in ("R2", "R3")}
    for r, d in report.items():
        print(f"{r}  modes {d['mode_share_pct']}  spikes removed {d['spikes_removed']}")
        for k in ("lidar_raw", "lidar_clean", "v2v_odo", "v2v_odo_win"):
            s = d[k]
            if s.get("n") and s.get("rms") is not None:
                print(f"   {k:12s} n={s['n']:3d}  RMS {s['rms']:.3f}  mean {s['mean']:+.3f}  "
                      f"max|e| {s['max_abs']:.3f}  min gap {s['min_gap']:.3f}")
    if len(sys.argv) > 2:
        with open(sys.argv[2], "w", encoding="utf-8") as fh:
            json.dump(report, fh, indent=1)


if __name__ == "__main__":
    main()
