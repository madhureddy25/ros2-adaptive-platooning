#!/usr/bin/env python3
"""
Envelope / fallback study on the PyChrono twin. Same seeds, same scenarios -> paired comparison
against the plain adaptive controller (adaptive time-gap + delay compensation).

Arms (--arms):
  2 (default) : adaptive+dc  vs  adaptive+dc+env
  4           : + adaptive+dc+acc and adaptive+dc+env+acc  (onboard range-sensor fallback)

Campaigns (--campaign):
  normal       5 standard communication conditions, no blackout
  blackout     severe link (100 ms, 10 Hz, 5%) + full V2V blackout, random start 30-50 s, length 2-4 s
  stress       blackout + leader hard brake (8 m/s dip) starting 0.3 s AFTER blackout start
  stress-early brake starts 0.5 s BEFORE the blackout
  jitter       100 ms mean delay, 10 Hz, 5% loss, per-packet jitter 50 / 100 / 200 ms (objective 1)
  high-delay   only the high-delay normal condition (200 ms, 10 Hz, 5%) - the one that is CRITICAL
  both         normal + blackout
  bursty       100 ms, 10 Hz, 30% loss in Gilbert-Elliott bursts of 4 packets (2026-11-29, controller upgrades)
  slowlink     high-delay link (200 ms, 10 Hz, 5%) + blackout (random 30-50 s, 2-4 s) + 3 m/s brake 0.3 s into it
  gpsjump      20 Hz link; from 30 s the leader broadcasts its position 6 m too far ahead; 8 m/s brake at 35 s
Arms for the upgraded fallback: --arms-list adaptive+dc,adaptive+dc+acc,adaptive+dc+acc2 (fallback2.py);
  refined fallback (R1 + R2): adaptive+dc+acc3 (fallback2.FallbackV3) - may run alone, paired by seed with earlier runs

Options:
  --controller cacc|dmpc|consensus|ftc|marl|sscacc|ccp|sscacc_u|sscacc_u2  follower law under the layers (default cacc)
  --set KEY=VAL        fixed parameter override for ALL arms, repeatable
                       e.g. --set C6.SENSOR_KW.noise_std=0.15 --set C6.SENSOR_BURST_RATE=0.2
  --sweep KEY=v1,v2,.. sensitivity sweep: the baseline arm runs once, every other arm once per value
                       e.g. --sweep C6.FB_ON=0.3,0.5,0.8   --sweep LE.V_CAP_FRAC.CRITICAL=0.65,0.75,0.85
  --arms-list A,B,..   explicit arms instead of --arms (adaptive+dc is always included as the reference)
                       e.g. --arms-list adaptive+dc,adaptive+dc+env+acc  (cheaper sweeps)
  --tag NAME           extra label in the output file name
  --seed-start N       first seed (201 / 301 for held-out runs)

Override keys: LE.<name>[.<item>] (link_envelope), AF.<name> (acc_fallback), C6.<name>[.<item>]
(chrono_six_adaptive). Unknown keys raise an error, so a typo cannot silently do nothing.

Output: envelope_study_runs_<campaign>_v3[_4arm][_<controller>][_sweep-..][_<tag>][_seeds<N>].csv
All arms use the same continuous throttle map (smooth_act=True).
2026-11-28: the per-run CSV also records min_gap12_w / min_gap23_w / min_ttc_w (whole run after the launch)
and l2_v21_w / l2_v32_w (string stability); the summary uses the whole-run minima. The legacy minima were
taken from t = 34 s only and could miss a dip or blackout that started earlier; --legacy-window reproduces
the old summary exactly. An existing output file is moved to *_prev_<time>.csv instead of overwritten.
"""
import os, sys, csv, math, random, argparse, re, statistics as st
from multiprocessing import Pool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

CASES = [("baseline",0.10,0.05,500.0),("moderate",0.10,0.05,50.0),("degraded",0.10,0.05,20.0),
         ("severe",0.10,0.05,10.0),("high-delay",0.20,0.05,10.0)]
JITTER_CASES = [("jitter-50ms",0.10,0.05,10.0,0.05),("jitter-100ms",0.10,0.05,10.0,0.10),
                ("jitter-200ms",0.10,0.05,10.0,0.20)]
ARMS = {2: ["adaptive+dc", "adaptive+dc+env"],
        4: ["adaptive+dc", "adaptive+dc+env", "adaptive+dc+acc", "adaptive+dc+env+acc"]}
BASE = "adaptive+dc"
KEYS = ["collision","min_gap12","min_gap23","min_ttc","rms_ge3","amp_v32","rms_jerk3","mean_v1",
        "info_age_ms","info_age_max_ms","frac_warn","frac_crit","frac_limited","frac_fb","fb_switches",
        "pkt_out_of_order",
        "min_gap12_w","min_gap23_w","min_ttc_w","l2_v21_w","l2_v32_w","t_dist0",   # whole-run (2026-11-28)
        "frac_guard","xc_triggers",                                                 # '+acc2' modes (2026-11-29)
        "frac_corr","corr_events"]                                                  # '+acc3' modes (R2)
CAMPAIGN_EXTRA = {"bursty": dict(burst=4.0), "slowlink": dict(brake_depth=3.0),
                  "gpsjump": dict(gps_fault=(1, 30.0, 6.0))}
LEGACY = False          # --legacy-window: summarise with the old t >= 34 s minima

def blackout_for(seed):
    r = random.Random(777 + seed)
    return (round(r.uniform(30.0, 50.0), 2), round(r.uniform(2.0, 4.0), 2))

def _num(v):
    try: return int(v) if re.fullmatch(r"-?\d+", v) else float(v)
    except ValueError: return v

def job(task):
    import chrono_six_adaptive as C
    camp, seed = task["campaign"], task["seed"]
    if camp in ("blackout", "stress", "stress-early", "slowlink"):
        bo = blackout_for(seed)
    elif camp == "gpsjump":
        bo = (30.0, 0.0)                          # no blackout; only places the 8 m/s brake at 30 + 5 s
    else:
        bo = None
    off = {"stress": 0.3, "stress-early": -0.5, "slowlink": 0.3, "gpsjump": 5.0}.get(camp)
    ex = CAMPAIGN_EXTRA.get(camp, {})
    r = C.run_scenario(task["mode"], task["delay"], task["loss"], task["rate"], seed, task["outdir"],
                       watch=False, write_csv=False, blackout=bo, brake_offset=off, smooth_act=True,
                       controller=task["controller"], jitter=task["jitter"], overrides=task["overrides"],
                       brake_depth=ex.get("brake_depth", 8.0), burst=ex.get("burst", 1.0),
                       gps_fault=ex.get("gps_fault"))
    row = dict(campaign=camp, case=task["case"], seed=seed, mode=task["mode"], arm=task["arm"],
               controller=task["controller"], sweep_key=task["sweep_key"], sweep_val=task["sweep_val"],
               overrides=";".join(f"{k}={v}" for k, v in sorted(task["overrides"].items())),
               blackout_start=bo[0] if bo else "", blackout_len=bo[1] if bo else "")
    row.update({k: r.get(k, float("nan")) for k in KEYS})
    print(f"  done {camp:8s} {task['case']:14s} seed {seed} {task['arm']:30s} minGap "
          f"{gap(row):.2f} m  {'COLLISION' if r['collision'] else 'safe'}", flush=True)
    return row

def gap(r):
    if not LEGACY and r.get("min_gap12_w") == r.get("min_gap12_w") and "min_gap12_w" in r:
        return min(r["min_gap12_w"], r["min_gap23_w"])          # whole run after the launch
    return min(r["min_gap12"], r["min_gap23"])                  # legacy window (t >= 34 s)

def ttc_of(r):
    if not LEGACY and "min_ttc_w" in r and r["min_ttc_w"] == r["min_ttc_w"]:
        return r["min_ttc_w"]
    return r["min_ttc"]

def summarise(rows, arms):
    case_order = ([c[0] for c in CASES] + [c[0] for c in JITTER_CASES] + ["severe+BO", "severe+BO+brake"]
                  + ["bursty-30%", "high-delay+BO", "gps+6m"])
    groups = sorted(set((r["campaign"], r["case"]) for r in rows), key=lambda g: (g[0], case_order.index(g[1])))
    W = 132
    print("\n" + "="*W)
    print(f"{'campaign/case':28s} {'arm':30s} | {'gap mean':>8s} {'gap p5':>7s} | {'TTC p5*':>7s} | {'jerk':>5s} "
          f"{'V1':>6s} | {'coll':>4s} {'fb%':>5s} | vs {BASE}: bigger gap, mean dGap [95% CI]")
    print("-"*W)
    for g in groups:
        G = [r for r in rows if (r["campaign"], r["case"]) == g]
        byarm = {a: {r["seed"]: r for r in G if r["arm"] == a} for a in arms}
        ref = BASE if byarm.get(BASE) else arms[0]                # --skip-base: the first arm is the reference
        seeds = sorted(byarm[ref])
        for a in arms:
            if not byarm[a]: continue
            L = [byarm[a][s] for s in seeds]
            gs = sorted(gap(r) for r in L)
            p5 = gs[max(0, int(math.floor(0.05*(len(gs)-1))))]
            ttc = sorted((ttc_of(r) if math.isfinite(ttc_of(r)) else 99.0) for r in L if not r["collision"])
            ttc5 = ttc[max(0, int(math.floor(0.05*(len(ttc)-1))))] if ttc else float("nan")
            line = (f"{g[0]+'/'+g[1]:28s} {a:30s} | {st.mean(gs):8.2f} {p5:7.2f} | {ttc5:7.2f} | "
                    f"{st.mean(r['rms_jerk3'] for r in L):5.2f} {st.mean(r['mean_v1'] for r in L):6.2f} | "
                    f"{sum(bool(r['collision']) for r in L):4d} {100*st.mean(r['frac_fb'] for r in L):5.1f} |")
            if a != ref and len(seeds) > 1:
                d = [gap(byarm[a][s]) - gap(byarm[ref][s]) for s in seeds]
                mu = st.mean(d); se = st.stdev(d)/math.sqrt(len(d)); t = 2.01 if len(d) >= 40 else 2.09
                line += f" {sum(x > 0 for x in d)}/{len(d)}, {mu:+.2f} [{mu-t*se:+.2f}, {mu+t*se:+.2f}] m"
            print(line)
        print("-"*W)
    print("* TTC p5 over runs WITHOUT collision (TTC is meaningless once vehicles overlap).")
    print("  gap / TTC: " + ("LEGACY window t >= 34 s" if LEGACY else "whole run after the launch (t >= 20 s)"))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--campaign", choices=["normal","blackout","stress","stress-early","jitter","high-delay","both",
                                           "bursty","slowlink","gpsjump"], default="both")
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--seed-start", type=int, default=101)
    ap.add_argument("--arms", type=int, choices=[2, 4], default=2)
    ap.add_argument("--controller", default="cacc", choices=["cacc","dmpc","consensus","ftc","marl","sscacc","ccp",
                                                             "sscacc_u", "sscacc_u2"])
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VAL")
    ap.add_argument("--sweep", default=None, metavar="KEY=v1,v2,...")
    ap.add_argument("--arms-list", default=None)
    ap.add_argument("--skip-base", action="store_true",
                    help="with --arms-list: do not re-run the adaptive+dc reference (pair with earlier runs by seed)")
    ap.add_argument("--tag", default="")
    ap.add_argument("--legacy-window", action="store_true", help="summarise with the old t >= 34 s minima")
    a = ap.parse_args()
    global LEGACY
    LEGACY = a.legacy_window

    fixed = {}
    for kv in a.set:
        k, v = kv.split("=", 1); fixed[k.strip()] = _num(v.strip())
    sweep_key, sweep_vals = None, [None]
    if a.sweep:
        sweep_key, vs = a.sweep.split("=", 1); sweep_key = sweep_key.strip()
        sweep_vals = [_num(x.strip()) for x in vs.split(",")]

    modes = ARMS[a.arms]
    if a.arms_list:
        modes = [BASE] + [m.strip() for m in a.arms_list.split(",") if m.strip() and m.strip() != BASE]
        if a.skip_base and len(modes) > 1:
            modes = modes[1:]
    outdir = os.path.dirname(os.path.abspath(__file__))
    seeds = list(range(a.seed_start, a.seed_start + a.seeds))
    if a.campaign in ("normal", "both"):
        scen = [("normal", c, d, l, r, 0.0) for (c, d, l, r) in CASES]
    else:
        scen = []
    if a.campaign == "high-delay":
        scen = [("normal", c, d, l, r, 0.0) for (c, d, l, r) in CASES if c == "high-delay"]
    if a.campaign in ("blackout", "both"):
        scen += [("blackout", "severe+BO", 0.10, 0.05, 10.0, 0.0)]
    if a.campaign in ("stress", "stress-early"):
        scen += [(a.campaign, "severe+BO+brake", 0.10, 0.05, 10.0, 0.0)]
    if a.campaign == "jitter":
        scen += [("jitter", c, d, l, r, j) for (c, d, l, r, j) in JITTER_CASES]
    if a.campaign == "bursty":
        scen += [("bursty", "bursty-30%", 0.10, 0.30, 10.0, 0.0)]
    if a.campaign == "slowlink":
        scen += [("slowlink", "high-delay+BO", 0.20, 0.05, 10.0, 0.0)]
    if a.campaign == "gpsjump":
        scen += [("gpsjump", "gps+6m", 0.10, 0.05, 20.0, 0.0)]

    tasks, arm_labels = [], []
    for m in modes:
        for val in (sweep_vals if (sweep_key and m != BASE) else [None]):
            label = m if val is None else f"{m} @{val}"
            ov = dict(fixed)
            if val is not None: ov[sweep_key] = val
            arm_labels.append(label)
            for (camp, case, d, l, r, j) in scen:
                for s in seeds:
                    tasks.append(dict(campaign=camp, case=case, delay=d, loss=l, rate=r, jitter=j, seed=s,
                                      mode=m, arm=label, controller=a.controller, overrides=ov,
                                      sweep_key=sweep_key or "", sweep_val="" if val is None else val,
                                      outdir=outdir))
    print(f"{len(tasks)} runs ({len(arm_labels)} arms, controller {a.controller}"
          + (f", sweep {sweep_key}={sweep_vals}" if sweep_key else "")
          + (f", fixed {fixed}" if fixed else "") + f"), {a.jobs} parallel jobs")
    if a.jobs > 1:
        with Pool(a.jobs) as p: rows = p.map(job, tasks)
    else:
        rows = [job(t) for t in tasks]

    tag = a.tag or "_".join(re.sub(r"[^A-Za-z0-9.]+", "-", f"{k}={v}") for k, v in sorted(fixed.items()))
    armtag = ("_arms-" + "-".join(m.replace("adaptive+dc", "dc").replace("+", "") for m in modes if m != BASE)) if a.arms_list \
             else ("" if a.arms == 2 else "_4arm")
    fn = (f"envelope_study_runs_{a.campaign}_v3" + armtag
          + ("" if a.controller == "cacc" else f"_{a.controller}")
          + (f"_sweep-{re.sub(r'[^A-Za-z0-9.]+', '-', sweep_key)}" if sweep_key else "")
          + (f"_{tag}" if tag else "")
          + ("" if a.seed_start == 101 else f"_seeds{a.seed_start}") + ".csv")
    import mc_utils as U
    with open(U.safe_output(os.path.join(outdir, fn)), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    summarise(rows, arm_labels)
    print(f"per-run rows: {fn}")

if __name__ == "__main__":
    main()
