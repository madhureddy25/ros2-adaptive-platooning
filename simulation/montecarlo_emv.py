#!/usr/bin/env python3
"""
montecarlo_emv.py -- seeded Monte-Carlo campaign for the EMERGENCY-VEHICLE PREEMPTION scenario.

Runs chrono_emv_preempt.run_emv over {strategies} x {beacon ON, beacon OFF/sensor} x N seeds,
each with per-seed randomised conditions (initial separation, EMV speed, comm delay/loss,
sensor dropouts). For every run it records the full acceptance set and checks the explicit
safety thresholds; it then aggregates pass-rate, worst-case EMV separation, timings and
collisions per (strategy, beacon) cell, with 95% confidence intervals.

Acceptance (per run, from chrono_emv_preempt): detected AND lane cleared before the EMV
reached the tail AND EMV passed AND min EMV separation >= EMV_SAFE AND min inter-vehicle
gap >= vehicle length AND deterministic-safety invariant held AND no collision.

Compute note: each run is a full ~60-90 s headless Chrono sim. Start SMALL, then scale.
    python montecarlo_emv.py --strategies baseline --seeds 3 --jobs 2        # smoke test
    python montecarlo_emv.py --strategies baseline,dmpc --seeds 50 --jobs 8  # the campaign
    python montecarlo_emv.py --beacon on   --seeds 50 --jobs 8               # beacon only
Output: printed aggregate table + montecarlo_emv_summary.csv (one row per run) +
        montecarlo_emv_agg.csv (one row per strategy x beacon cell). Never overwritten: an existing file is
        moved to *_prev_<time>.csv first; --tag adds a suffix. --strategies all = the original 6;
        all+sscacc = the 6 + the string-stable CACC. Runs that CRASH are reported and excluded from the
        pass rate (before 2026-11-28 they were silently counted as scenario failures).
"""
import sys, os, math, csv, argparse, time, traceback
import concurrent.futures as cf

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())
try:
    import strategy_adapter as sa
    import chrono_emv_preempt as emv
    import mc_utils as U
except Exception:
    print("[FAIL] import chrono_emv_preempt / strategy_adapter (run from project root, chrono_env)")
    print(traceback.format_exc()); sys.exit(1)

HERE=os.path.dirname(os.path.abspath(__file__))
METRIC_FIELDS=["strategy","seed","beacon","emv_speed","emv_behind","comm_delay_ms","comm_loss_pct",
               "detected","t_detect","t_yield","det_to_yield_s","t_lane_clear","t_emv_reach_tail",
               "lane_clear_before_arrival","t_pass","t_reform","clear_time_s","reform_time_s",
               "min_emv_sep_m","min_gap_m","emv_safe_ok","gap_safe_ok","invariant_ok","collision","verdict"]


def _worker(task):
    """One (strategy, seed, use_beacon) run in a worker process. Picklable, module-level."""
    strategy, seed, use_beacon = task
    try:
        return emv.run_emv(strategy=strategy, seed=seed, use_beacon=use_beacon,
                           watch=False, randomize=True, outdir=HERE, write_csv=False, verbose=False)
    except Exception as e:
        return dict(strategy=strategy, seed=seed, beacon=int(use_beacon), verdict=0,
                    collision=0, detected=0, error=str(e))


# ---- stats helpers ----
def _clean(xs): return [x for x in xs if x is not None and not (isinstance(x,float) and math.isnan(x))]
def mean(xs):
    xs=_clean(xs); return sum(xs)/len(xs) if xs else float('nan')
def std(xs):
    xs=_clean(xs)
    if len(xs)<2: return 0.0
    m=mean(xs); return math.sqrt(sum((x-m)**2 for x in xs)/(len(xs)-1))
def ci95(xs):
    return U.ci95(xs)                       # Student-t (1.96 was too narrow for small seed counts)
def pct(xs,p):
    xs=sorted(_clean(xs))
    if not xs: return float('nan')
    k=(len(xs)-1)*p/100.0; lo=int(math.floor(k)); hi=int(math.ceil(k))
    return xs[lo] if lo==hi else xs[lo]+(xs[hi]-xs[lo])*(k-lo)
def f(x,n=2):
    if x is None or (isinstance(x,float) and math.isnan(x)): return "  -"
    return f"{x:.{n}f}"


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--strategies",default="baseline",help="comma list; e.g. baseline,dmpc or 'all'")
    ap.add_argument("--seeds",type=int,default=50)
    ap.add_argument("--beacon",choices=["both","on","off"],default="both")
    ap.add_argument("--jobs",type=int,default=1,help="parallel worker processes")
    ap.add_argument("--seed0",type=int,default=101,help="first seed")
    ap.add_argument("--tag",default="",help="suffix for the output files")
    args=ap.parse_args()

    orig=getattr(sa,"ORIGINAL_STRATEGIES",sa.STRATEGIES)
    req=(orig if args.strategies=="all" else (list(orig)+["sscacc"] if args.strategies=="all+sscacc"
                                             else args.strategies.split(",")))
    strategies=[s.strip() for s in req if s.strip() in sa.STRATEGIES]
    beacons={"both":[True,False],"on":[True],"off":[False]}[args.beacon]
    seeds=list(range(args.seed0, args.seed0+args.seeds))
    tasks=[(s,sd,b) for s in strategies for b in beacons for sd in seeds]
    total=len(tasks)

    print("="*104)
    print("  MONTE-CARLO  Emergency-Vehicle Preemption")
    print("="*104)
    print(f"  strategies: {strategies}")
    print(f"  beacon: {args.beacon}   seeds: {args.seeds} ({seeds[0]}..{seeds[-1]})   total runs: {total}")
    print("  (each run is a full ~60-90 s headless Chrono sim)\n")

    rows=[]; done=0; t0=time.time()
    if args.jobs and args.jobs>1:
        with cf.ProcessPoolExecutor(max_workers=args.jobs) as ex:
            for M in ex.map(_worker,tasks):
                rows.append(M); done+=1
                if M.get("error"): print(f"   [error] {M.get('strategy')} seed={M.get('seed')}: {M['error']}")
                if done%max(1,len(seeds))==0 or done==total:
                    el=time.time()-t0; eta=el/done*(total-done)
                    print(f"   ... {done}/{total} runs   elapsed {el/60:.1f} min   eta {eta/60:.1f} min")
    else:
        for tk in tasks:
            rows.append(_worker(tk)); done+=1
            if rows[-1].get("error"): print(f"   [error] {tk[0]} seed={tk[1]}: {rows[-1]['error']}")
            el=time.time()-t0; eta=el/done*(total-done)
            print(f"   {tk[0]:9s} beacon={'ON ' if tk[2] else 'OFF'} seed={tk[1]}  "
                  f"[{done}/{total}]  elapsed {el/60:.1f}m eta {eta/60:.1f}m")

    # ---- per-run CSV ----
    scsv=U.safe_output(U.tagged(os.path.join(HERE,"montecarlo_emv_summary.csv"),args.tag))
    try:
        with open(scsv,"w",newline="") as fh:
            w=csv.DictWriter(fh,fieldnames=METRIC_FIELDS+["error"],extrasaction="ignore"); w.writeheader()
            for r in rows: w.writerow({k:r.get(k) for k in METRIC_FIELDS+["error"]})
        print(f"\n  per-run CSV: {os.path.basename(scsv)}")
    except Exception as e:
        print(f"  [WARN] per-run CSV: {e}")

    # ---- aggregate per (strategy, beacon) ----
    print("\n"+"="*104)
    print("  AGGREGATE  (pass-rate, worst EMV separation, timings; 95% CI on min separation)")
    print("="*104)
    hdr=("  %-10s %-7s %5s %7s %6s %6s  %-18s %7s %7s %7s %6s" %
         ("strategy","beacon","runs","pass%","coll","invOK","minEMVsep m[p5|min|CI]","det s","clear s","reform s","laneOK%"))
    print(hdr); print("  "+"-"*132)
    agg=[]
    for s in strategies:
        for b in beacons:
            gall=[r for r in rows if r.get("strategy")==s and r.get("beacon")==int(b)]
            g=[r for r in gall if not r.get("error")]          # crashed runs are not scenario failures
            nerr=len(gall)-len(g)
            if not g: continue
            n=len(g); npass=sum(r.get("verdict",0) for r in g); coll=sum(r.get("collision",0) for r in g)
            invok=sum(r.get("invariant_ok",0) for r in g)
            seps=[r.get("min_emv_sep_m") for r in g]
            lo,hi=ci95(seps)
            laneok=sum(r.get("lane_clear_before_arrival",0) for r in g)
            row=dict(strategy=s,beacon=("ON" if b else "OFF"),runs=n,crashed=nerr,
                     pass_pct=100.0*npass/n, collisions=coll, invariant_ok=invok,
                     min_sep_mean=mean(seps),min_sep_p5=pct(seps,5),min_sep_worst=min(_clean(seps),default=float('nan')),
                     min_sep_ci_lo=lo,min_sep_ci_hi=hi,
                     det_time=mean([r.get("t_detect") for r in g]),
                     clear_time=mean([r.get("clear_time_s") for r in g]),
                     reform_time=mean([r.get("reform_time_s") for r in g]),
                     lane_ok_pct=100.0*laneok/n)
            agg.append(row)
            print("  %-10s %-7s %5d %6.0f %6d %6d  %5s|%4s|[%4s,%4s] %7s %7s %7s %6.0f" % (
                s, row["beacon"], n, row["pass_pct"], coll, invok,
                f(row["min_sep_p5"]), f(row["min_sep_worst"]), f(lo), f(hi),
                f(row["det_time"]), f(row["clear_time"]), f(row["reform_time"]), row["lane_ok_pct"]))
    okrows=[r for r in rows if not r.get("error")]
    tot_runs=len(okrows); tot_pass=sum(r.get("verdict",0) for r in okrows); tot_coll=sum(r.get("collision",0) for r in okrows)
    print("  "+"-"*132)
    print(f"  TOTAL: {tot_pass}/{tot_runs} PASS   collisions: {tot_coll}   wall time {(time.time()-t0)/60:.1f} min"
          + (f"   CRASHED runs (excluded): {len(rows)-len(okrows)}" if len(rows)>len(okrows) else ""))
    print("="*104)
    acsv=U.safe_output(U.tagged(os.path.join(HERE,"montecarlo_emv_agg.csv"),args.tag))
    try:
        if agg:
            with open(acsv,"w",newline="") as fh:
                w=csv.DictWriter(fh,fieldnames=list(agg[0].keys())); w.writeheader(); w.writerows(agg)
            print(f"  aggregate CSV: {os.path.basename(acsv)}")
    except Exception as e:
        print(f"  [WARN] aggregate CSV: {e}")
    return 0


if __name__=="__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)
