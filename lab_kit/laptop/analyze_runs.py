#!/usr/bin/env python3
"""
analyze_runs.py - metrics of every rover run + aggregate tables (mean +- 95 % CI over seeds), and the calibration fits.

    python laptop/analyze_runs.py runs [--logs lab_logs] [--stage P6]     -> results/runs_<stage>.csv + _summary.md
    python laptop/analyze_runs.py pwmfit --rover R2 [--write]             C5: PWM map from logs c5_R2_*
    python laptop/analyze_runs.py t10 [--logs lab_logs]                    E-stop / link-loss timing
    (T1 lag, T2 brake, T3-T8 evidence: python rover_evidence.py ... on the same CSVs)

Per follower and run (RUN phase only): RMS spacing error against the constant-time-headway target d0 + h v (LiDAR clear
gap, h = the time gap in force), minimum clear gap and time-to-collision, string ratios (R2/R1, R3/R2) when the leader
dips, commanded jerk RMS, share of cycles in ACC / BLEND, information age (mean / p95 / max), V2V packets sent (event
strategy savings), loop time p99, outcome and the first safety latch. Same metric definitions as the twin (thesis).
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import statistics as st
import sys
from typing import Dict, List

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
sys.path.insert(0, KIT)

import rover_evidence as RE  # noqa: E402
from rover_lab import config as C  # noqa: E402

T95 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228,
       15: 2.131, 20: 2.086, 30: 2.042}


def t95(dof: int) -> float:
    if dof <= 0:
        return float("nan")
    keys = sorted(T95)
    for k in keys:
        if dof <= k:
            return T95[k]
    return 1.96


def mci(xs: List[float]):
    xs = [x for x in xs if x is not None and isinstance(x, (int, float)) and math.isfinite(x)]
    if not xs:
        return None, None, 0
    m = st.mean(xs)
    if len(xs) < 2:
        return m, None, 1
    return m, t95(len(xs) - 1) * st.stdev(xs) / math.sqrt(len(xs)), len(xs)


def runs_in(logs: str) -> Dict[str, List[str]]:
    out: Dict[str, List[str]] = {}
    for f in glob.glob(os.path.join(logs, "*_R[123].csv")):
        base = f[:-7]
        out.setdefault(base, []).append(f)
    return out


def load_meta(path_csv: str) -> dict:
    p = path_csv[:-4] + "_meta.json"
    if os.path.exists(p):
        with open(p) as fh:
            return json.load(fh)
    return {}


def load_summary(path_csv: str) -> dict:
    p = path_csv[:-4] + "_summary.json"
    if os.path.exists(p):
        with open(p) as fh:
            return json.load(fh)
    return {}


def follower_metrics(log: dict, meta: dict) -> dict:
    rows = [r for r in log["rows"] if str(r.get("phase", "")).startswith("RUN")]
    d0 = ((meta.get("params") or {}).get("d0")) or 0.9
    errs, ages, acc, jerk = [], [], 0, []
    prev = None
    for r in rows:
        if r.get("lidar_valid") and r.get("lidar_gap") is not None and r.get("h") is not None and r.get("v") is not None:
            errs.append(r["lidar_gap"] - (d0 + r["h"] * r["v"]))
        if r.get("pred_age") is not None:
            ages.append(r["pred_age"])
        if r.get("mode") in ("ACC", "BLEND"):
            acc += 1
        if prev is not None and r.get("a_des") is not None and prev.get("a_des") is not None and r["t"] > prev["t"]:
            jerk.append((r["a_des"] - prev["a_des"]) / (r["t"] - prev["t"]))
        prev = r
    lm = sorted(r["loop_ms"] for r in rows if r.get("loop_ms") is not None)
    sf = RE.analyse_safety(dict(log, rows=rows)) if rows else {}
    return dict(rms_gap_err_m=(math.sqrt(st.mean(e * e for e in errs)) if errs else None),
                mean_gap_err_m=(st.mean(errs) if errs else None),
                min_gap_m=sf.get("min_clear_gap_m"), min_ttc_s=sf.get("min_ttc_s"),
                jerk_rms=(math.sqrt(st.mean(j * j for j in jerk)) if jerk else None),
                acc_share_pct=(100.0 * acc / len(rows) if rows else None),
                age_mean_ms=(1000 * st.mean(ages) if ages else None),
                age_p95_ms=(1000 * RE.pct(ages, 95) if ages else None),
                age_max_ms=(1000 * max(ages) if ages else None),
                loop_p99_ms=(lm[int(0.99 * (len(lm) - 1))] if lm else None), cycles=len(rows))


def analyse_run(files: List[str]) -> dict:
    logs = [RE.read_log(f) for f in sorted(files)]
    by = {lg["rover"]: lg for lg in logs}
    meta = load_meta(sorted(files)[-1])
    spec = meta.get("spec") or {}
    out = dict(run_id=spec.get("run_id") or os.path.basename(sorted(files)[0])[:-7], stage=spec.get("stage", ""),
               cond=spec.get("cond", ""), strategy=spec.get("strategy", ""), seed=spec.get("seed"),
               config=spec.get("config"), adaptive=spec.get("adaptive"), comp=spec.get("comp"),
               envelope=spec.get("envelope"), fallback=spec.get("fallback"), profile=spec.get("profile"),
               clock=(meta.get("clock") or {}).get("mode"))
    for f in files:
        s = load_summary(f)
        rv = s.get("rover") or RE.read_log(f)["rover"]
        out[f"{rv}_outcome"] = s.get("outcome")
        out[f"{rv}_reason"] = s.get("reason")
        out[f"{rv}_tx"] = s.get("tx")
        out[f"{rv}_tx_opp"] = s.get("tx_opportunities")
        out[f"{rv}_battery_start"] = s.get("battery_start_v")
    for rv in ("R2", "R3"):
        if rv in by:
            m = follower_metrics(by[rv], load_meta([f for f in files if f.endswith(f"_{rv}.csv")][0]))
            out.update({f"{rv}_{k}": v for k, v in m.items()})
    if "R1" in by and len(by) > 1:
        s = RE.analyse_string(logs)
        for k, v in (s.get("ratios") or {}).items():
            out[f"string_{k.replace('/', '_')}_peak"] = v["peak_ratio"]
            out[f"string_{k.replace('/', '_')}_l2"] = v["l2_ratio"]
        out["string_note"] = s.get("note", "")
    return out


KEYS = ["R2_rms_gap_err_m", "R3_rms_gap_err_m", "R2_min_gap_m", "R3_min_gap_m", "string_R2_R1_peak",
        "string_R3_R2_peak", "R2_jerk_rms", "R3_jerk_rms", "R2_acc_share_pct", "R3_acc_share_pct", "R2_age_mean_ms",
        "R3_age_mean_ms", "R2_age_max_ms", "R3_loop_p99_ms"]


def cmd_runs(a) -> int:
    rs = runs_in(a.logs)
    rows = []
    for base, files in sorted(rs.items()):
        try:
            r = analyse_run(files)
        except Exception as e:                                # keep going on one broken log
            print(f"skip {base}: {e!r}")
            continue
        if a.stage and r.get("stage") != a.stage:
            continue
        rows.append(r)
    if not rows:
        print("no runs found")
        return 1
    os.makedirs(a.out, exist_ok=True)
    tag = a.stage or "all"
    cols = sorted({k for r in rows for k in r})
    first = ["run_id", "stage", "cond", "strategy", "seed", "adaptive", "comp", "envelope", "fallback", "config"]
    cols = first + [c for c in cols if c not in first]
    p = os.path.join(a.out, f"runs_{tag}.csv")
    with open(p, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    groups: Dict[tuple, List[dict]] = {}
    for r in rows:
        arm = f"{r['strategy']} a{_b(r['adaptive'])} c{_b(r['comp'])} e{_b(r['envelope'])} f{_b(r['fallback'])}"
        groups.setdefault((r["stage"], arm, r["cond"]), []).append(r)
    L = [f"# Rover runs - {tag} ({len(rows)} runs)", "", "Mean +- 95 % CI over seeds (t distribution). a/c/e/f = "
         "adaptive gap / delay compensation / envelope / ACC fallback on (1) or off (0).", "",
         "| stage | arm | cond | n | " + " | ".join(KEYS) + " | outcomes |",
         "|---|---|---|---|" + "---|" * len(KEYS) + "---|"]
    for (stage, arm, cond), g in sorted(groups.items()):
        cells = []
        for k in KEYS:
            m, ci, n = mci([r.get(k) for r in g])
            cells.append("-" if m is None else (f"{m:.3f}" if ci is None else f"{m:.3f} +- {ci:.3f}"))
        outs = {}
        for r in g:
            for rv in ("R1", "R2", "R3"):
                o = r.get(f"{rv}_outcome")
                if o and o != "DONE":
                    outs[f"{rv} {o}"] = outs.get(f"{rv} {o}", 0) + 1
        L.append(f"| {stage} | {arm} | {cond} | {len(g)} | " + " | ".join(cells) + f" | {outs or 'all DONE'} |")
    md = os.path.join(a.out, f"runs_{tag}_summary.md")
    with open(md, "w") as fh:
        fh.write("\n".join(L) + "\n")
    print("\n".join(L))
    print(f"\n-> {p}\n-> {md}")
    return 0


def _b(x):
    return "1" if x in (True, "True", "true", 1) else "0"


def cmd_pwmfit(a) -> int:
    files = sorted(glob.glob(os.path.join(a.logs, f"c5_{a.rover}_pwmsteps_*_{a.rover}.csv")))
    if not files:
        print(f"no logs c5_{a.rover}_pwmsteps_*_{a.rover}.csv in {a.logs}")
        return 1
    pts = []
    for f in files:
        rows = RE.read_log(f)["rows"]
        lev: Dict[int, List[dict]] = {}
        for r in rows:
            ph = str(r.get("phase", ""))
            if ph.startswith("RUN:pwm"):
                lev.setdefault(int(ph[7:]), []).append(r)
        for pwm, rr in sorted(lev.items()):
            t_end = rr[-1]["t"]
            sel = [r for r in rr if r["t"] >= t_end - 1.5]
            if len(sel) < 8:
                continue
            ts, xs = [r["t"] for r in sel], [r["x"] for r in sel]
            tm, xm = st.mean(ts), st.mean(xs)
            stt = sum((t - tm) ** 2 for t in ts)
            v = sum((t - tm) * (x - xm) for t, x in zip(ts, xs)) / stt if stt > 0 else 0.0
            pts.append((pwm, v))
            print(f"  {os.path.basename(f)}: PWM {pwm:3d} -> steady {v:.4f} m/s")
    use = [(p, v) for p, v in pts if v > 0.03]
    if len(use) < 3:
        print("too few moving levels")
        return 1
    vs, ps = [v for _, v in use], [p for p, _ in use]
    vm, pm = st.mean(vs), st.mean(ps)
    k = sum((v - vm) * (p - pm) for v, p in zip(vs, ps)) / sum((v - vm) ** 2 for v in vs)
    db = pm - k * vm
    res = max(abs(p - (db + k * v)) for v, p in zip(vs, ps))
    brk = []
    for f in glob.glob(os.path.join(a.logs, f"c5_{a.rover}_breakaway_*_{a.rover}_summary.json")):
        with open(f) as fh:
            b = json.load(fh).get("breakaway_pwm")
        if b:
            brk.append(b)
    print(f"\nFIT {a.rover}: PWM = {db:.1f} + {k:.1f} * v   (max residual {res:.1f} PWM; breakaway PWM {brk or 'n/a'})")
    print(f"   -> pwm_per_mps {k:.1f}, pwm_deadband {db:.1f};  v_max at PWM 90 = {(90 - db) / k:.3f} m/s")
    if a.write:
        C.save_calibration(a.rover, dict(pwm_per_mps=round(k, 1), pwm_deadband=round(db, 1)),
                           note=f"C5 fit from {len(files)} runs: PWM = {db:.1f} + {k:.1f} v, max resid {res:.1f}, "
                                f"breakaway {brk}")
        print("rover_calib.json updated - push it: python laptop/orchestrator.py push-calib")
    return 0


def cmd_t10(a) -> int:
    for f in sorted(glob.glob(os.path.join(a.logs, "t10_*_summary.json"))):
        with open(f) as fh:
            s = json.load(fh)
        lg = RE.read_log(f.replace("_summary.json", ".csv"))
        rows = lg["rows"]
        t_stop = next((r["t"] for r in rows if r.get("safety_state") == "STOP"), None)
        moving = [r for r in rows if r.get("v") is not None and r["v"] > 0.01]
        t_rest = next((r["t"] for r in rows if t_stop is not None and r["t"] >= t_stop and (r.get("v") or 0) <= 0.005),
                      None)
        print(f"{s['run_id']:28s} {s['outcome']:5s} {str(s['reason'])[:34]:34s} rover rx->zero "
              f"{(s.get('estop') or {}).get('rx_to_zero_ms')} ms; wheels at rest "
              f"{(t_rest - t_stop) if (t_rest and t_stop) else None} s after the STOP cycle; moving cycles {len(moving)}")
    print("Laptop-side round trips (E-stop -> ACK) are printed by the orchestrator and kept in session_<date>.csv.")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("runs")
    p.add_argument("--logs", default=os.path.join(KIT, "lab_logs"))
    p.add_argument("--stage", default=None)
    p.add_argument("--out", default=os.path.join(KIT, "lab_results"))
    p = sp.add_parser("pwmfit")
    p.add_argument("--rover", required=True, choices=list(C.ORDER))
    p.add_argument("--logs", default=os.path.join(KIT, "lab_logs"))
    p.add_argument("--write", action="store_true")
    p = sp.add_parser("t10")
    p.add_argument("--logs", default=os.path.join(KIT, "lab_logs"))
    a = ap.parse_args(argv)
    return {"runs": cmd_runs, "pwmfit": cmd_pwmfit, "t10": cmd_t10}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
