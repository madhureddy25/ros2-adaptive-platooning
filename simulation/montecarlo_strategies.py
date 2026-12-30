#!/usr/bin/env python3
"""
montecarlo_strategies.py  --  Monte-Carlo for the follower controllers (baseline + dmpc, consensus, event,
ftc, marl, and the string-stable sscacc), matching the statistical rigor of chrono8_montecarlo
(conditions x seeds), on the same twin.

For each strategy, over the CHRONO-7 condition matrix x N random seeds it collects the spacing error, the
minimum gap (mean + 5th percentile = safety tail), car-to-car string-stability gains and collisions, and
reports the PAIRED difference vs baseline (same seeds -> valid paired stats, Student-t 95 % CI). Reuses
chrono_multistrategy.run_any so controller, physics, scenario and channel are identical to the head-to-head
comparison; only the seed/condition vary.

Metrics (see chrono_six_adaptive._whole_window_metrics):
  RMS gap error vs the adaptive h (legacy 'rms_ge3') and vs the time gap the law really kept ('rms_ge3_own';
  differs for sscacc and marl), min gap / min TTC over the whole run after the launch, string-stability
  L2 gains V1->V2 and V2->V3 over the window that starts at this seed's first leader dip, collisions.
  The legacy fixed-window metrics (min_gap23, amp_v32 from t = 34 s) are kept in the per-run CSV.

Compute note: runs = |strategies| x |conditions| x seeds, each a full ~60-100 s sim. Start SMALL.
    python montecarlo_strategies.py --strategies baseline,sscacc --seeds 3 --jobs 4         # smoke test
    python montecarlo_strategies.py --strategies baseline,sscacc --seeds 20 --jobs 8        # 200 runs
    python montecarlo_strategies.py --seeds 20 --jobs 8                                      # original 6
    python montecarlo_strategies.py --strategies baseline,dmpc --cases severe,high-delay --seeds 30
Output (never overwrites: an existing file is moved to *_prev_<time>.csv first; --tag adds a suffix):
    montecarlo_strategies_summary[_tag].csv   one row per strategy x condition
    montecarlo_strategies_runs[_tag].csv      one row per run (all metrics, legacy + new)
"""
import sys, os, math, csv, argparse, traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())
try:
    import chrono_multistrategy as ms
except Exception:
    print("[FAIL] import chrono_multistrategy (run from project root, in chrono_env)")
    print(traceback.format_exc()); sys.exit(1)
import mc_utils as U

import concurrent.futures as _cf

RUN_KEYS = ["rms_ge3", "rms_ge3_own", "ge3_own_bias", "ge3_own_sd", "h3_own_mean", "h3_mean", "min_gap12_w", "min_gap23_w", "min_ttc_w",
            "l2_v21_w", "l2_v32_w", "amp_v21_w", "amp_v32_w", "rms_ades3", "min_gap23", "amp_v32", "t_dist0"]


def _worker(task):
    """Run ONE (strategy, condition, seed) sim in a worker process. Picklable + module-level."""
    s, c, delay, loss, rate, sd = task
    outdir = os.path.dirname(os.path.abspath(__file__))
    out = {"strategy": s, "case": c, "seed": sd, "collision": False, "error": None}
    try:
        r = ms.run_any(s, delay, loss, rate, sd, outdir, write_csv=False)
        for k in RUN_KEYS:
            out[k] = r.get(k, float("nan"))
        out["collision"] = bool(r["collision"])
    except Exception as e:
        out["error"] = f"{type(e).__name__}: {e}"
        for k in RUN_KEYS:
            out[k] = float("nan")
    return out


ALLCASES = {name: (name, d, l, r) for (name, d, l, r) in ms.CHRONO7_CASES}
STRATS = ms.STRATEGIES                                   # the original 6 ('all')
KNOWN = STRATS + list(getattr(ms, "EXTRA_STRATEGIES", []))
f = lambda x, n=2: "  -" if x is None or (isinstance(x, float) and (math.isnan(x) or math.isinf(x))) else f"{x:.{n}f}"


def _min_gap(r):
    a, b = r.get("min_gap12_w"), r.get("min_gap23_w")
    xs = [x for x in (a, b) if x is not None and not (isinstance(x, float) and math.isnan(x))]
    return min(xs) if xs else float("nan")


def _paired(base, other, key, rel=False):
    """per-seed differences other - base (or relative improvement % of base when rel)."""
    d = []
    for sd, b in base.items():
        o = other.get(sd)
        if o is None or o.get("error") or b.get("error"):
            continue
        x, y = b.get(key), o.get(key)
        if x is None or y is None or any(isinstance(v, float) and math.isnan(v) for v in (x, y)):
            continue
        if rel:
            if x > 1e-9:
                d.append(100.0 * (x - y) / x)
        else:
            d.append(y - x)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--strategies", default=",".join(STRATS),
                    help="comma list from " + ",".join(KNOWN) + "; default = the original 6; 'all+sscacc' = 7")
    ap.add_argument("--cases", default="", help="comma list of CHRONO-7 cases; default all")
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--seed0", type=int, default=101, help="first seed (101 = the design seeds; 301+ = fresh)")
    ap.add_argument("--jobs", type=int, default=1, help="parallel worker processes (independent runs)")
    ap.add_argument("--tag", default="", help="suffix for the output files")
    args = ap.parse_args()
    outdir = os.path.dirname(os.path.abspath(__file__))

    req = (STRATS + ["sscacc"] if args.strategies.strip() == "all+sscacc"
           else [s.strip() for s in args.strategies.split(",")])
    strategies = [s for s in req if s in KNOWN]
    bad = [s for s in req if s and s not in KNOWN]
    if bad:
        print(f"[montecarlo] unknown strategies ignored: {bad}  (choose from {KNOWN})")
    cases = [c for c in (args.cases.split(",") if args.cases else list(ALLCASES)) if c in ALLCASES]
    seeds = list(range(args.seed0, args.seed0 + args.seeds))
    total = len(strategies) * len(cases) * len(seeds)

    print("=" * 112)
    print(f"  MONTE-CARLO ({len(strategies)} controllers)  conditions x seeds  --  same twin as the head-to-head")
    print("=" * 112)
    print(f"  strategies: {strategies}")
    print(f"  conditions: {cases}   seeds: {args.seeds} ({seeds[0]}..{seeds[-1]})   total runs: {total}")
    print("  (each run is a full ~60-100 s sim; this takes a while)\n")

    runs = []
    tasks = [(s, c, ALLCASES[c][1], ALLCASES[c][2], ALLCASES[c][3], sd)
             for s in strategies for c in cases for sd in seeds]
    done = 0
    if args.jobs and args.jobs > 1:
        import time as _t
        print(f"  running in parallel: {args.jobs} workers  (progress every ~{len(seeds)} runs)\n")
        t0 = _t.time()
        with _cf.ProcessPoolExecutor(max_workers=args.jobs) as ex:
            for res in ex.map(_worker, tasks):
                runs.append(res); done += 1
                if res["error"]:
                    print(f"   [error] {res['strategy']}/{res['case']}/{res['seed']}: {res['error']}")
                if done % max(1, len(seeds)) == 0 or done == total:
                    el = _t.time() - t0; eta = el / done * (total - done)
                    print(f"   ... {done}/{total} runs   elapsed {el/60:.1f} min   eta {eta/60:.1f} min")
    else:
        for t in tasks:
            res = _worker(t); runs.append(res); done += 1
            if res["error"]:
                print(f"   [error] {res['strategy']}/{res['case']}/{res['seed']}: {res['error']}")
            if done % max(1, len(seeds)) == 0 or done == total:
                print(f"   {t[0]:10s} {t[1]:11s}: [{done}/{total}]")

    by = {}
    for r in runs:
        by.setdefault((r["strategy"], r["case"]), {})[r["seed"]] = r

    print("\n" + "=" * 112)
    print("  RESULTS  (mean over seeds, failed runs excluded; paired differences vs baseline, same seeds, t 95% CI)")
    print("  RMS = V3 gap error: vs the adaptive h | vs the h the law kept; bias = mean of the latter (+ = more gap).")
    print("  minGap/TTC: whole run after the launch.")
    print("  L2 = string-stability gain of the speed deviation after the first leader dip (<= 1: attenuates).")
    print("=" * 112)
    rows = []
    have_base = "baseline" in strategies
    for c in cases:
        _, delay, loss, rate = ALLCASES[c]
        print(f"\n  {c.upper()}  ({delay*1000:.0f} ms / {rate:.0f} Hz / {loss*100:.0f}% loss)")
        print("    %-9s %-6s %-6s %-6s %-12s %-6s %-13s %-13s %-5s %-4s %s" % (
            "strategy", "RMSadp", "RMSown", "bias", "minGap(p5)", "TTCp5", "L2 V1>V2 max", "L2 V2>V3 max", "coll",
            "fail", "own-RMS impr% vs base [CI] | L2 V1>V2 diff [CI]"))
        base = by.get(("baseline", c), {})
        for s in strategies:
            R = [r for r in by.get((s, c), {}).values()]
            ok = [r for r in R if not r["error"]]
            nfail = len(R) - len(ok)
            coll = sum(1 for r in ok if r["collision"])
            gaps = [_min_gap(r) for r in ok]
            ttcs = [r["min_ttc_w"] for r in ok if not r["collision"] and r["min_ttc_w"] == r["min_ttc_w"]
                    and not math.isinf(r["min_ttc_w"])]
            l21 = [r["l2_v21_w"] for r in ok]; l32 = [r["l2_v32_w"] for r in ok]
            txt = ""
            dr = dl = []
            if have_base and s != "baseline":
                other = by.get((s, c), {})
                dr = _paired(base, other, "rms_ge3_own", rel=True)
                dl = _paired(base, other, "l2_v21_w")
                lo, hi = U.ci95(dr); lo2, hi2 = U.ci95(dl)
                txt = f"{f(U.mean(dr),1)}% [{f(lo,1)},{f(hi,1)}] | {f(U.mean(dl),3)} [{f(lo2,3)},{f(hi2,3)}]"
            print("    %-9s %6s %6s %6s %5s(%5s) %6s %6s %6s %6s %6s %3d/%-3d %-3d %s" % (
                s, f(U.mean([r["rms_ge3"] for r in ok])), f(U.mean([r["rms_ge3_own"] for r in ok])),
                f(U.mean([r["ge3_own_bias"] for r in ok])), f(U.mean(gaps)), f(U.pct(gaps, 5)),
                f(U.pct(ttcs, 5), 1), f(U.mean(l21), 3), f(max(U.clean(l21), default=float("nan")), 3),
                f(U.mean(l32), 3), f(max(U.clean(l32), default=float("nan")), 3), coll, len(ok), nfail, txt))
            rows.append(dict(strategy=s, case=c, delay_ms=delay*1000, rate_hz=rate, loss_pct=loss*100,
                             seeds=len(R), failed=nfail, collisions=coll,
                             rms_mean=U.mean([r["rms_ge3"] for r in ok]), rms_std=U.std([r["rms_ge3"] for r in ok]),
                             rms_own_mean=U.mean([r["rms_ge3_own"] for r in ok]),
                             gap_bias_own_mean=U.mean([r["ge3_own_bias"] for r in ok]),
                             gap_sd_own_mean=U.mean([r["ge3_own_sd"] for r in ok]),
                             h_own_mean=U.mean([r["h3_own_mean"] for r in ok]),
                             min_gap_w_mean=U.mean(gaps), min_gap_w_p5=U.pct(gaps, 5), min_ttc_w_p5=U.pct(ttcs, 5),
                             l2_v21_mean=U.mean(l21), l2_v21_max=max(U.clean(l21), default=float("nan")),
                             l2_v32_mean=U.mean(l32), l2_v32_max=max(U.clean(l32), default=float("nan")),
                             legacy_min_gap23_mean=U.mean([r["min_gap23"] for r in ok]),
                             legacy_vamp_mean=U.mean([r["amp_v32"] for r in ok]),
                             dRMSown_pct_vs_base=(U.mean(dr) if dr else None),
                             dRMSown_ci=(None if not dr else "[%.2f, %.2f]" % U.ci95(dr)),
                             dL2_v21_vs_base=(U.mean(dl) if dl else None),
                             dL2_v21_ci=(None if not dl else "[%.4f, %.4f]" % U.ci95(dl))))
    ok_all = [r for r in runs if not r["error"]]
    tot_coll = sum(1 for r in ok_all if r["collision"])
    nfail = len(runs) - len(ok_all)
    print("\n" + "=" * 112)
    print(f"  SAFETY: {tot_coll} collisions in {len(ok_all)} completed runs" + (f"  ({nfail} runs FAILED - see [error] lines)" if nfail else ""))
    suffix = args.tag
    for name, data in (("montecarlo_strategies_summary.csv", rows), ("montecarlo_strategies_runs.csv", runs)):
        path = U.safe_output(U.tagged(os.path.join(outdir, name), suffix))
        try:
            if data:
                with open(path, "w", newline="") as fh:
                    w = csv.DictWriter(fh, fieldnames=list(data[0].keys())); w.writeheader(); w.writerows(data)
                print(f"  wrote {os.path.basename(path)}")
        except Exception as e:
            print(f"  [WARN] {name}: {e}")
    print("=" * 112)
    return 0 if not nfail else 3


if __name__ == "__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)
