#!/usr/bin/env python3
"""
CHRONO-8: Monte-Carlo robustness of the fixed / adaptive-h / adaptive-h+delay-comp
controllers. Repeats the CHRONO-7 condition matrix over many random seeds (different
packet-loss realizations AND a different leader-disturbance schedule per seed: 2-4 cosine
dips starting 24-54 s) and reports mean +/- std, 5th-percentile safety, collision counts,
and PAIRED per-seed % improvement with a Student-t 95% CI.

It reuses the FROZEN CHRONO-6 implementation unchanged (imports run_scenario etc.);
nothing in src/ or the controller is modified. Headless only.

Answers (per the plan):
  Q1 does delay-comp CONSISTENTLY reduce spacing error?  paired dRMS% mean+/-CI per condition
  Q2 does adaptation keep SAFETY?                        min gap (whole run) mean/p5, collisions
  Q3 does it keep STRING STABILITY?                      L2 speed-deviation gains V1->V2, V2->V3
  Q4 what does adaptation COST?                          mean h, max gap

2026-11-28: the safety and string-stability columns now use windows that match each seed's dips
(chrono_six_adaptive._whole_window_metrics). The legacy columns (min gap / velocity amplitude from
t = 34 s with a 30-33.5 s baseline, designed for the single CHRONO-6 dip) stay in the CSV
(legacy_*) so earlier numbers can be reproduced.

Run from project root, in chrono_env:
    python chrono8_montecarlo.py                      # 5 conditions x 4 modes x 8 seeds
    python chrono8_montecarlo.py --seeds 20 --jobs 8
    python chrono8_montecarlo.py --cases severe,high-delay --seeds 20
    python chrono8_montecarlo.py --quick              # 2 conditions x 4 modes x 5 seeds
Outputs are never overwritten (an existing file is moved to *_prev_<time> first; --tag adds a suffix).
"""
import sys, os, math, csv, argparse, traceback
import concurrent.futures as _cf

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())

try:
    import chrono_six_adaptive as c6      # frozen CHRONO-6 implementation (imports pychrono)
except Exception:
    print("[FAIL] could not import chrono_six_adaptive (run in chrono_env, project root)")
    print(traceback.format_exc()); sys.exit(1)
import mc_utils as U

MODES = ["fixed","adaptive","adaptive+dc","fixed+dc"]   # 4-way ablation: + prediction-only (fixed+dc)
ALLCASES = {name:(name,d,l,r) for (name,d,l,r) in c6.CHRONO7_CASES}
METRICS = ["rms_ge3","peak_ge3","frac_bad3","min_gap23","max_gap23","amp_v32","rec_v3","h3_mean",
           "min_gap12_w","min_gap23_w","min_ttc_w","l2_v21_w","l2_v32_w","amp_v21_w","amp_v32_w"]

mean, std, pct, ci95 = U.mean, U.std, U.pct, U.ci95


def f(x,nd=2):
    if x is None or (isinstance(x,float) and (math.isnan(x) or math.isinf(x))): return "  -"
    return f"{x:.{nd}f}"


def _job(task):
    cname, mode, delay, loss, rate, sd, outdir = task
    try:
        r = c6.run_scenario(mode,delay,loss,rate,sd,outdir,watch=False,write_csv=False)
        return cname, mode, sd, {k: r.get(k, float('nan')) for k in METRICS + ["collision"]}, None
    except Exception as e:
        return cname, mode, sd, None, f"{type(e).__name__}: {e}"


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--seeds",type=int,default=8)
    ap.add_argument("--seed0",type=int,default=101,help="first seed (101 = design seeds; 301+ = fresh)")
    ap.add_argument("--cases",type=str,default="",help="comma list; default all")
    ap.add_argument("--quick",action="store_true",help="severe+high-delay x 5 seeds")
    ap.add_argument("--jobs",type=int,default=1,help="parallel worker processes")
    ap.add_argument("--tag",default="",help="suffix for the output files")
    args=ap.parse_args()
    outdir=os.path.dirname(os.path.abspath(__file__))

    if args.quick:
        case_names=["severe","high-delay"]; nseeds=5
    else:
        case_names=(args.cases.split(",") if args.cases else [n for (n,_,_,_) in c6.CHRONO7_CASES])
        nseeds=args.seeds
    case_names=[c for c in case_names if c in ALLCASES]
    seeds=list(range(args.seed0,args.seed0+nseeds))
    total=len(case_names)*len(MODES)*len(seeds)

    print("="*100)
    print("  CHRONO-8  MONTE-CARLO ROBUSTNESS  (frozen CACC; fixed / adaptive-h / adaptive-h+DC / fixed+DC)")
    print("="*100)
    print(f"  conditions: {', '.join(case_names)}   modes: {MODES}   seeds: {nseeds} ({seeds[0]}..{seeds[-1]})")
    print(f"  total runs: {total} (headless, ~64 s sim each). This takes a while -- please wait.")
    print("  " + "-"*96)

    data={c:{m:{k:[] for k in METRICS} for m in MODES} for c in case_names}
    coll={c:{m:0 for m in MODES} for c in case_names}
    fail={c:{m:0 for m in MODES} for c in case_names}
    per_seed={c:{m:{} for m in MODES} for c in case_names}

    tasks=[(c,m,ALLCASES[c][1],ALLCASES[c][2],ALLCASES[c][3],sd,outdir) for c in case_names for m in MODES for sd in seeds]
    def _store(res):
        cname,mode,sd,r,err=res
        if err:
            fail[cname][mode]+=1; print(f"   [error] {cname}/{mode}/{sd}: {err}"); return
        for k in METRICS: data[cname][mode][k].append(r[k])
        if r["collision"]: coll[cname][mode]+=1
        per_seed[cname][mode][sd]=r
    done=0
    if args.jobs and args.jobs>1:
        with _cf.ProcessPoolExecutor(max_workers=args.jobs) as ex:
            for res in ex.map(_job,tasks):
                _store(res); done+=1
                if done%max(1,len(seeds))==0: print(f"   ... {done}/{total} runs")
    else:
        for t in tasks:
            _store(_job(t)); done+=1
            if done%len(seeds)==0:
                cname,mode=t[0],t[1]; d=data[cname][mode]
                gaps=[min(a,b) for a,b in zip(d["min_gap12_w"],d["min_gap23_w"])]
                print(f"   {cname:11s} {mode:12s}: rms {f(mean(d['rms_ge3']))}+/-{f(std(d['rms_ge3']))}  "
                      f"minGap {f(mean(gaps))} (p5 {f(pct(gaps,5))})  L2 V1>V2 {f(mean(d['l2_v21_w']),3)} "
                      f"V2>V3 {f(mean(d['l2_v32_w']),3)}  coll {coll[cname][mode]}/{nseeds}   [{done}/{total}]")

    def paired(cname, ma, mb, key, rel=True):
        out=[]
        for sd in seeds:
            ra=per_seed[cname][ma].get(sd); rb=per_seed[cname][mb].get(sd)
            if not ra or not rb: continue
            xa, xb = ra[key], rb[key]
            if any(isinstance(v,float) and math.isnan(v) for v in (xa,xb)): continue
            if rel:
                if xa>1e-9: out.append(100.0*(xa-xb)/xa)
            else:
                out.append(xb-xa)
        return out

    print("\n" + "="*100)
    print("  RESULTS  (mean +/- std over seeds; paired improvements, Student-t 95% CI)")
    print("  minGap: whole run after launch.  L2: speed-deviation gain after the seed's first leader dip.")
    print("="*100)
    rows=[]
    for cname in case_names:
        _,delay,loss,rate=ALLCASES[cname]
        print(f"\n  {cname.upper()}  ({delay*1000:.0f} ms / {rate:.0f} Hz / {loss*100:.0f}% loss)")
        print("    %-13s %-15s %-17s %-17s %-17s %-8s" % ("mode","RMS gapErr(m)","min gap m (p5)","L2 V1>V2 (max)","L2 V2>V3 (max)","coll"))
        for mode in MODES:
            d=data[cname][mode]
            gaps=[min(a,b) for a,b in zip(d["min_gap12_w"],d["min_gap23_w"])]
            print("    %-13s %6s +/-%-6s %7s (%5s) %8s (%6s) %8s (%6s) %3d/%d%s" % (
                mode, f(mean(d["rms_ge3"])), f(std(d["rms_ge3"])),
                f(mean(gaps)), f(pct(gaps,5)),
                f(mean(d["l2_v21_w"]),3), f(max(U.clean(d["l2_v21_w"]),default=float('nan')),3),
                f(mean(d["l2_v32_w"]),3), f(max(U.clean(d["l2_v32_w"]),default=float('nan')),3),
                coll[cname][mode], nseeds, (f"  ({fail[cname][mode]} failed)" if fail[cname][mode] else "")))
        pr=paired(cname,"fixed","adaptive+dc","rms_ge3"); lo,hi=ci95(pr)
        print(f"    -> delay-comp RMS improvement vs fixed: {f(mean(pr),1)}% +/- {f(std(pr),1)}%  "
              f"95%CI [{f(lo,1)}, {f(hi,1)}]%   (paired, n={len(pr)})")
        pr2=paired(cname,"fixed+dc","adaptive+dc","rms_ge3")
        if pr2:
            lo2,hi2=ci95(pr2)
            print(f"    -> headway-adaptation RMS gain (adaptive+dc vs fixed+dc): {f(mean(pr2),1)}% +/- {f(std(pr2),1)}%  "
                  f"95%CI [{f(lo2,1)}, {f(hi2,1)}]%   (paired, n={len(pr2)})")
        pg=[]
        for sd in seeds:
            rf=per_seed[cname]["fixed"].get(sd); ra=per_seed[cname]["adaptive"].get(sd)
            if not rf or not ra: continue
            gf=min(rf["min_gap12_w"],rf["min_gap23_w"]); ga=min(ra["min_gap12_w"],ra["min_gap23_w"])
            if gf>1e-9: pg.append(100.0*(ga-gf)/gf)
        lo3,hi3=ci95(pg)
        print(f"    -> adaptive-h min-gap change vs fixed (whole run): {f(mean(pg),1)}%  95%CI [{f(lo3,1)}, {f(hi3,1)}]%  (safety margin)")
        for mode in MODES:
            d=data[cname][mode]
            gaps=[min(a,b) for a,b in zip(d["min_gap12_w"],d["min_gap23_w"])]
            rows.append(dict(case=cname,delay_ms=delay*1000,rate_hz=rate,loss_pct=loss*100,mode=mode,seeds=nseeds,
                             failed=fail[cname][mode],
                             rms_ge3_mean=mean(d["rms_ge3"]),rms_ge3_std=std(d["rms_ge3"]),
                             peak_ge3_mean=mean(d["peak_ge3"]),frac_bad3_mean=mean(d["frac_bad3"]),
                             min_gap_w_mean=mean(gaps),min_gap_w_std=std(gaps),min_gap_w_p5=pct(gaps,5),
                             min_ttc_w_p5=pct([x for x in d["min_ttc_w"] if not math.isinf(x)],5),
                             l2_v21_mean=mean(d["l2_v21_w"]),l2_v21_max=max(U.clean(d["l2_v21_w"]),default=float('nan')),
                             l2_v32_mean=mean(d["l2_v32_w"]),l2_v32_max=max(U.clean(d["l2_v32_w"]),default=float('nan')),
                             amp_v21_w_mean=mean(d["amp_v21_w"]),amp_v32_w_mean=mean(d["amp_v32_w"]),
                             max_gap23_mean=mean(d["max_gap23"]),rec_v3_mean=mean(d["rec_v3"]),h3_mean=mean(d["h3_mean"]),
                             legacy_min_gap23_mean=mean(d["min_gap23"]),legacy_min_gap23_p5=pct(d["min_gap23"],5),
                             legacy_amp_v32_mean=mean(d["amp_v32"]),collisions=coll[cname][mode]))
    print("\n" + "="*100)
    tot_coll=sum(coll[c][m] for c in case_names for m in MODES)
    tot_fail=sum(fail[c][m] for c in case_names for m in MODES)
    print(f"  SAFETY: {tot_coll} collisions across {total-tot_fail} completed runs" + (f" ({tot_fail} FAILED)" if tot_fail else "") + ".")
    print("  Q1 delay-comp reduces spacing error -> paired CIs above.   Q2 safety -> whole-run min gap + collisions.")
    print("  Q3 string stability -> L2 gains (<= 1 attenuates).        Q4 cost -> mean h and max gap in the CSV.")
    print("="*100)

    scsv=U.safe_output(U.tagged(os.path.join(outdir,"chrono8_montecarlo_summary.csv"),args.tag))
    try:
        with open(scsv,"w",newline="") as fh:
            w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        print(f"  summary CSV: {os.path.basename(scsv)}")
    except Exception as e:
        print(f"  [WARN] CSV: {e}")

    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        x=list(range(len(case_names))); col={"fixed":"#1f77b4","adaptive":"#ff7f0e","adaptive+dc":"#d62728","fixed+dc":"#2ca02c"}
        fig,axs=plt.subplots(1,3,figsize=(15,4.6))
        for m in MODES:
            axs[0].errorbar(x,[mean(data[c][m]["rms_ge3"]) for c in case_names],yerr=[std(data[c][m]["rms_ge3"]) for c in case_names],
                            fmt="o-",color=col[m],capsize=3,label=m)
            g=[[min(a,b) for a,b in zip(data[c][m]["min_gap12_w"],data[c][m]["min_gap23_w"])] for c in case_names]
            axs[1].errorbar(x,[mean(v) for v in g],yerr=[std(v) for v in g],fmt="s-",color=col[m],capsize=3,label=m)
            axs[2].errorbar(x,[mean(data[c][m]["l2_v21_w"]) for c in case_names],yerr=[std(data[c][m]["l2_v21_w"]) for c in case_names],
                            fmt="^-",color=col[m],capsize=3,label=f"{m} V1>V2")
            axs[2].plot(x,[mean(data[c][m]["l2_v32_w"]) for c in case_names],":",color=col[m],marker="v")
        axs[0].set_ylabel("RMS gap err vs active h (m)"); axs[0].set_title("Spacing regulation (mean+/-std)")
        axs[1].axhline(c6.VEHICLE_LENGTH,color="k",ls=":",label="veh len")
        axs[1].set_ylabel("min gap, whole run (m)"); axs[1].set_title("Safety margin (mean+/-std)")
        axs[2].axhline(1.0,color="k",ls=":")
        axs[2].set_ylabel("L2 speed-deviation gain (solid V1>V2, dotted V2>V3)"); axs[2].set_title("String stability (mean+/-std)")
        for a in axs:
            a.set_xticks(x); a.set_xticklabels(case_names,fontsize=8,rotation=20); a.grid(alpha=0.3); a.legend(fontsize=7)
        fig.suptitle(f"CHRONO-8 Monte-Carlo ({nseeds} seeds): fixed vs adaptive-h vs adaptive-h+delay-comp",fontsize=12)
        fig.tight_layout(rect=[0,0,1,0.95])
        fn=U.safe_output(U.tagged(os.path.join(outdir,"fig_chrono8_montecarlo.png"),args.tag))
        fig.savefig(fn,dpi=150); plt.close(fig)
        print(f"  figure: {os.path.basename(fn)}")
    except Exception as e:
        print(f"  [note] plot skipped (matplotlib?): {e}  -- CSV written")
    return 0


if __name__=="__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)
