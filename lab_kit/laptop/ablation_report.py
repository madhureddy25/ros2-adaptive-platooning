#!/usr/bin/env python3
"""
ablation_report.py - analysis of the thesis 2x2 on hardware (plan P6) and of the headway-switching test (plan W2).

    python laptop/ablation_report.py P6          table on screen + lab_results/ablation_P6.md
    python laptop/ablation_report.py W2
    python laptop/ablation_report.py P6 --logs <lab_logs folder>

For every condition and arm (mean +- 95 % CI over the seeds whose three rovers ended DONE):
  RMS spacing error in the WINDOW (gap_metrics v2v_odo_win: 4 s after START to the leader's final stop), the minimum
  gap in the window, the whole-run RMS (the P9NL metric), the speed-dip ratio R3/R2 and the jerk RMS of R2 and R3.
Then paired differences, seed by seed (mean +- 95 % CI, and in how many seeds the difference has the expected sign):
  P6  compensation  aX_con - aX_coff  (for X = off, on)   window RMS      expected < 0  (prediction gives the accuracy)
      adaptation    aon_cY - aoff_cY  (for Y = off, on)   window min gap  expected > 0  (the adaptive gap gives margin)
                                                          window RMS      expected >= 0 (no accuracy gain from it)
  W2  stepped - rate-limited (hstep - hrate)              ratio R3/R2, jerk, window RMS   Haneesh et al.: worse (> 0)
      rate-limited - fixed   (hrate - hfixed)             window min gap                  expected > 0
The expected directions are the simulation's (paper Section 5.1 and Table 6). At rover scale (0.22 m/s, 0.1-0.2 s of
age) the offset v x age that compensation removes is only 2-5 cm, close to the other errors, so the compensation effect
may come out small: report what the data show. Why the window: the whole-run minimum gap is the 0.90 m start / end gap
in every arm (2026-12-07 SIL and P9NL logs), so it cannot show the margin; the simulation also scores after the launch.
"""
from __future__ import annotations

import argparse
import math
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import campaign_tools as CT  # noqa: E402
import campaigns as CP  # noqa: E402
import seed_check as SC  # noqa: E402

FOL = ("R2", "R3")
CONTRASTS = {
    "P6": [("compensation, fixed gap", "aoff_con", "aoff_coff", "rms_win", -1),
           ("compensation, adaptive gap", "aon_con", "aon_coff", "rms_win", -1),
           ("adaptation, no compensation", "aon_coff", "aoff_coff", "min_gap_win", +1),
           ("adaptation, compensation", "aon_con", "aoff_con", "min_gap_win", +1),
           ("adaptation, compensation (accuracy)", "aon_con", "aoff_con", "rms_win", 0)],
    "W2": [("stepped - rate-limited (dip ratio R3/R2)", "hstep", "hrate", "ratio32", +1),
           ("stepped - rate-limited (jerk)", "hstep", "hrate", "jerk", +1),
           ("stepped - rate-limited (accuracy)", "hstep", "hrate", "rms_win", +1),
           ("rate-limited - fixed (margin)", "hrate", "hfixed", "min_gap_win", +1)],
}
# 2026-12-10 pre-registration (PLATOON-X_RESULTS_LOG.md, "W2 analysis plan"), before any W2 run. W2 only; P6 unchanged.
# Primary: stepped - rate-limited on jerk (whole run) and dip ratio R3/R2; rate-limited - fixed on the minimum gap
# 6-13 s after START (the slowdown). Secondary: spacing error from first movement / 4 s / 6 s to the leader's stop.
CONTRASTS["W2"] = [("PRIMARY stepped - rate-limited (jerk, whole run)", "hstep", "hrate", "jerk", +1),
                   ("PRIMARY stepped - rate-limited (dip ratio R3/R2)", "hstep", "hrate", "ratio32", +1),
                   ("PRIMARY rate-limited - fixed (margin, min gap 6-13 s)", "hrate", "hfixed", "min_gap_dip", +1),
                   ("secondary stepped - rate-limited (RMS from first movement)", "hstep", "hrate", "rms_move", +1),
                   ("secondary stepped - rate-limited (RMS window 4 s)", "hstep", "hrate", "rms_win", +1),
                   ("secondary stepped - rate-limited (RMS from 6 s)", "hstep", "hrate", "rms_6", +1),
                   ("secondary rate-limited - fixed (min gap window 4 s, 7 Dec definition)", "hrate", "hfixed",
                    "min_gap_win", +1)]
METRICS_W2 = ("jerk", "ratio32", "min_gap_dip", "rms_move", "rms_win", "rms_6", "min_gap_win")
H_STEP_S = 0.05            # a switch = |dh| > 0.05 s in one cycle (the rate limit moves h by 0.02 s per 0.1 s cycle)
H_CAP = 1.2
DIP_WIN = (6.0, 13.0)      # s after the leader's START
METRICS = ("rms_win", "min_gap_win", "rms_all", "ratio32", "jerk")
LABEL = {"rms_win": "RMS window (m)", "min_gap_win": "min gap window (m)", "rms_all": "RMS whole run (m)",
         "ratio32": "dip ratio R3/R2", "jerk": "jerk RMS (m/s^3)",
         "min_gap_dip": "min gap 6-13 s (m)", "rms_move": "RMS from first movement (m)", "rms_6": "RMS from 6 s (m)"}


def gap_series(base: str, r: str):
    """(t after the leader's START, V2V/odometry gap, error vs d0 + h v, h, v) for every row of follower r (no speed
    filter), and the leader's (START, final-stop) times. Same gap and target as gap_metrics.py."""
    import gap_metrics as GM
    me, pr = GM.load(f"{base}_{r}.csv"), GM.load(f"{base}_{GM.PRED[r]}.csv")
    w = GM.leader_window(base)
    if w is None:
        return [], None
    pt, px, d0 = [float(x["t"]) for x in pr], [GM.fnum(x["x"]) for x in pr], GM.run_d0(base, r)
    out = []
    for x in me:
        v, h, xe = GM.fnum(x["v"]), GM.fnum(x["h"]), GM.fnum(x["x"])
        xp = GM.interp_x(pt, px, float(x["t"]))
        if None in (v, h, xe, xp):
            continue
        out.append((float(x["t"]) - w[2], xp - xe, xp - xe - (d0 + h * v), h, v))
    return out, (0.0, w[1] - w[2])


def extra_metrics(logs: str, run_id: str) -> dict:
    """W2 pre-registered measures for one run, per follower: min gap 6-13 s, RMS spacing error from first movement and
    from 6 s to the leader's stop (moving samples, v > V_MOVING as gap_metrics), h switches (|dh| > H_STEP_S per cycle)
    from START to the stop, first time h reaches H_CAP, and seconds h is below H_CAP after it first got there."""
    import gap_metrics as GM
    out: dict = {}
    for r in FOL:
        s, win = gap_series(os.path.join(logs, run_id), r)
        if not s or win is None:
            continue
        t_end = win[1]
        run = [p for p in s if 0.0 <= p[0] <= t_end]
        dip = [p[1] for p in run if DIP_WIN[0] <= p[0] <= DIP_WIN[1]]
        out[f"min_gap_dip_{r}"] = min(dip) if dip else None
        t_mv = next((p[0] for p in run if p[4] > GM.V_MOVING), None)
        for key, t0 in (("rms_move", t_mv), ("rms_6", 6.0)):
            e = [p[2] for p in run if t0 is not None and p[0] >= t0 and p[4] > GM.V_MOVING]
            out[f"{key}_{r}"] = math.sqrt(sum(x * x for x in e) / len(e)) if e else None
        hs = [(p[0], p[3]) for p in run]
        out[f"h_switch_{r}"] = sum(1 for a, b in zip(hs, hs[1:]) if abs(b[1] - a[1]) > H_STEP_S)
        t_cap = next((t for t, h in hs if h >= H_CAP - 1e-6), None)
        out[f"t_hcap_{r}"] = t_cap
        if t_cap is None:
            out[f"h_below_s_{r}"] = None
        else:
            after = [(t, h) for t, h in hs if t >= t_cap]
            out[f"h_below_s_{r}"] = sum(b[0] - a[0] for a, b in zip(after, after[1:]) if a[1] < H_CAP - 1e-6)
    return out


def per_run(logs: str, run) -> dict | None:
    """Metric values of one finished run (followers averaged where a metric has one value per follower)."""
    if SC.run_state(os.path.join(logs, run.run_id), run.rovers, run.check) not in ("DONE", "CHECK"):
        return None
    met = CT.run_metrics(logs, run.run_id)
    if not met:
        return None
    g, a = met["gap"], met.get("analyze") or {}
    out = {}
    for r in FOL:
        w = g[r].get("v2v_odo_win") or {}
        out[f"rms_win_{r}"] = w.get("rms")
        out[f"min_gap_win_{r}"] = w.get("min_gap")
        out[f"rms_all_{r}"] = g[r]["v2v_odo"].get("rms")
        out[f"jerk_{r}"] = a.get(f"{r}_jerk_rms")
    out["ratio32"] = a.get("string_R3_R2_peak")
    if run.run_id.startswith("w2_"):
        out.update(extra_metrics(logs, run.run_id))
    return out


def _vals(rows: list[dict], key: str) -> list[float]:
    return [x[key] for x in rows if isinstance(x.get(key), (int, float))]


def _ms(v: list[float]) -> str:
    if not v:
        return "-"
    h = SC.ci_half(v)
    return f"{st.mean(v):.3f}" + (f" +- {h:.3f}" if h is not None else "") + f" (n {len(v)})"


def _keys(metric: str) -> list[str]:
    return ["ratio32"] if metric == "ratio32" else [f"{metric}_{r}" for r in FOL]


def report(name: str, logs: str) -> str:
    runs = CP.plan(name, seeds=list(range(1, 11)))
    data: dict = {}                                         # (cond, arm) -> {seed: values}
    for run in runs:
        v = per_run(logs, run)
        if v is not None:
            data.setdefault((run.cond, run.arm), {})[CP.seed_of(run)] = v
    lines = [f"# {name}: arms and paired differences (generated by laptop/ablation_report.py)", ""]
    conds = []
    for r in runs:
        if r.cond not in conds:
            conds.append(r.cond)
    arms = CP.arms_of(runs)
    metrics = METRICS_W2 if name.upper() == "W2" else METRICS
    if name.upper() == "W2" and data:
        lines += ["## Manipulation check (reported first): did the stepped gap switch?", "",
                  f"Switches = cycles with |dh| > {H_STEP_S} s, START to the leader's stop. A run whose h stays at "
                  f"{H_CAP} s from early on tests only the start-up transition.", "",
                  "| Cond | Arm | Seed | Follower | switches | h first at 1.2 s (s) | time below 1.2 s after that (s) |",
                  "|---|---|---|---|---|---|---|"]
        for (cond, arm), byseed in sorted(data.items()):
            for sd, v in sorted(byseed.items()):
                for r in FOL:
                    th, hb = v.get(f"t_hcap_{r}"), v.get(f"h_below_s_{r}")
                    lines.append(f"| {cond} | {arm} | {sd} | {r} | {v.get(f'h_switch_{r}', '-')} | "
                                 f"{'-' if th is None else f'{th:.1f}'} | {'-' if hb is None else f'{hb:.1f}'} |")
        lines.append("")
    for cond in conds:
        lines += [f"## Condition {cond}", "", "| Arm | " + " | ".join(
            f"{LABEL[m]} {k[-2:] if k != 'ratio32' else ''}".strip() for m in metrics for k in _keys(m)) + " |",
            "|---|" + "---|" * sum(len(_keys(m)) for m in metrics)]
        for arm in arms:
            rows = list((data.get((cond, arm)) or {}).values())
            lines.append(f"| {arm} | " + " | ".join(_ms(_vals(rows, k)) for m in metrics for k in _keys(m)) + " |")
        lines.append("")
        cons = CONTRASTS.get(name.upper(), [])
        if cons:
            lines += ["| Paired difference (by seed) | Metric | Mean +- 95 % CI | Seeds with the expected sign |",
                      "|---|---|---|---|"]
            for label, a1, a0, metric, sign in cons:
                d1, d0 = data.get((cond, a1)) or {}, data.get((cond, a0)) or {}
                for k in _keys(metric):
                    diffs = [d1[s][k] - d0[s][k] for s in sorted(set(d1) & set(d0))
                             if isinstance(d1[s].get(k), (int, float)) and isinstance(d0[s].get(k), (int, float))]
                    if sign:
                        ok = sum(1 for x in diffs if x * sign > 0)
                        exp = f"{ok} of {len(diffs)} ({'<' if sign < 0 else '>'} 0)"
                    else:
                        exp = f"{sum(1 for x in diffs if x >= 0)} of {len(diffs)} (>= 0)"
                    who = "" if k == "ratio32" else f" {k[-2:]}"
                    lines.append(f"| {label} ({a1} - {a0}) | {LABEL[metric]}{who} | {_ms(diffs)} | {exp} |")
            lines.append("")
    if not data:
        lines.append("No finished runs of this plan in the log folder yet.")
    return "\n".join(lines) + "\n"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("plan", choices=["P6", "W2", "p6", "w2"])
    ap.add_argument("--logs", default=os.path.join(KIT, "lab_logs"))
    ap.add_argument("--no-save", action="store_true")
    a = ap.parse_args()
    text = report(a.plan.upper(), a.logs)
    print(text)
    if not a.no_save:
        os.makedirs(CT.RESULTS_DIR, exist_ok=True)
        p = os.path.join(CT.RESULTS_DIR, f"ablation_{a.plan.upper()}.md")
        with open(p, "w", encoding="utf-8") as fh:
            fh.write(text)
        print(f"saved {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
