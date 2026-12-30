#!/usr/bin/env python3
"""
Gain-sensitivity study for the adaptive time-gap law (before freezing CHRONO-8).

Purpose: show that the adaptive behaviour is NOT critically dependent on the single
gain KGAIN=7, i.e. that there is a reasonable design PLATEAU (gains ~5-9 all behave
sensibly), so 7 is a defensible nominal middle value rather than a number tuned to a
test scenario. This closes the obvious "you optimised the gain on your experiments"
reviewer attack.

Method (per the plan):
  * sweep KGAIN in {3, 5, 7, 9, 12}   (design range, NOT an optimisation)
  * on conditions: moderate / degraded / severe / high-delay
  * mode = adaptive+dc (the deployment controller); seed 42 (single-seed sensitivity)
  * look for a PLATEAU, not the minimum RMS. Do NOT judge by 'dev vs 0.5s nominal'.

It reuses the FROZEN CHRONO-6 run_scenario, overriding only the module-level KGAIN
for each run and restoring KGAIN=7.0 at the end. CACC and src/ untouched.

Run from project root, in chrono_env:
    python chrono_gain_sweep.py
"""
import sys, os, csv, traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.getcwd())

try:
    import chrono_six_adaptive as c6
except Exception:
    print("[FAIL] import chrono_six_adaptive (run in chrono_env, project root)")
    print(traceback.format_exc()); sys.exit(1)

GAINS = [3.0, 5.0, 7.0, 9.0, 12.0]
NOMINAL = 7.0
CASES = [(n,d,l,r) for (n,d,l,r) in c6.CHRONO7_CASES if n in ("moderate","degraded","severe","high-delay")]
MODE = "adaptive+dc"        # deployment controller
SEED = 42

def f(x,nd=2):
    if x is None: return "   -"
    return f"{x:.{nd}f}"

def main():
    outdir=os.path.dirname(os.path.abspath(__file__))
    orig_gain=c6.KGAIN
    print("="*96)
    print("  GAIN SENSITIVITY  adaptive time-gap law  (mode=%s, seed=%d; CACC frozen)" % (MODE,SEED))
    print("="*96)
    print(f"  law: h = clamp(H0 + KGAIN*(infoAge - S0), H0={c6.H0}, HMAX={c6.HMAX}); S0={c6.S0*1000:.0f}ms; "
          f"rate-lim {c6.HDOT_MAX}/s")
    print(f"  sweeping KGAIN in {GAINS} (nominal {NOMINAL}); looking for a PLATEAU, not a minimum.")
    print(f"  total runs: {len(GAINS)*len(CASES)}")

    rows=[]
    for (cname,delay,loss,rate) in CASES:
        print("\n  " + "="*90)
        print(f"  CONDITION {cname.upper()}  ({delay*1000:.0f} ms / {rate:.0f} Hz / {loss*100:.0f}% loss)")
        print("    %-6s %-16s | %-15s | %-8s %-8s %-8s" % (
            "gain","h3 mean/max (s)","gap: min/max (m)","rmsGE3","velAmp","frac>2m"))
        print("    " + "-"*74)
        for g in GAINS:
            c6.KGAIN=g
            r=c6.run_scenario(MODE,delay,loss,rate,SEED,outdir,watch=False,write_csv=False)
            star=" *" if abs(g-NOMINAL)<1e-9 else "  "
            print("    %5.0f%s %6s /%6s | %6s /%6s | %7s %7s %7s" % (
                g,star, f(r["h3_mean"]),f(r["h3_max"]),
                f(r["min_gap23"]),f(r["max_gap23"]),
                f(r["rms_ge3"]),f(r["amp_v32"]),f(r["frac_bad3"],2)))
            rows.append(dict(case=cname,delay_ms=delay*1000,rate_hz=rate,loss_pct=loss*100,kgain=g,
                             h3_mean=r["h3_mean"],h3_max=r["h3_max"],min_gap23=r["min_gap23"],
                             max_gap23=r["max_gap23"],rms_ge3=r["rms_ge3"],amp_v32=r["amp_v32"],
                             frac_bad3=r["frac_bad3"],rec_v3=r["rec_v3"],collision=r["collision"]))
    c6.KGAIN=orig_gain     # restore nominal (leave module unmutated)

    print("\n" + "="*96)
    print("  READ: at HIGH-DELAY (info-age ~200 ms) h saturates at HMAX for gain >= ~7, so 7/9/12")
    print("  behave identically -> a natural plateau. If gains 5/7/9 all give safe min-gap, bounded")
    print("  velocity amp and low spacing error, KGAIN=7 is a defensible NOMINAL value (not tuned).")
    print("  KGAIN restored to %.1f (module left unmutated)." % c6.KGAIN)
    print("="*96)

    scsv=os.path.join(outdir,"chrono_gain_sweep_summary.csv")
    try:
        with open(scsv,"w",newline="") as fh:
            w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        print(f"  summary CSV: {os.path.basename(scsv)}")
    except Exception as e:
        print(f"  [WARN] CSV: {e}")

    # plateau figure: metric vs gain, one line per condition
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        conds=sorted({r["case"] for r in rows}, key=lambda c:[cc[0] for cc in CASES].index(c) if c in [cc[0] for cc in CASES] else 99)
        conds=[c[0] for c in CASES]
        def line(ax,key,ylab,title,hline=None):
            for cname in conds:
                xs=[r["kgain"] for r in rows if r["case"]==cname]
                ys=[r[key] for r in rows if r["case"]==cname]
                ax.plot(xs,ys,"o-",label=cname)
            ax.axvline(NOMINAL,color="k",ls=":",lw=1.2,label=f"nominal {NOMINAL:.0f}")
            if hline is not None: ax.axhline(hline,color="r",ls=":")
            ax.set_xlabel("KGAIN"); ax.set_ylabel(ylab); ax.set_title(title); ax.grid(alpha=0.3); ax.legend(fontsize=7)
        fig,axs=plt.subplots(1,4,figsize=(18,4.3))
        line(axs[0],"h3_mean","mean time-gap h3 (s)","Time-gap response (saturates at HMAX)",c6.HMAX)
        line(axs[1],"min_gap23","min gap V2-V3 (m)","Safety margin",c6.VEHICLE_LENGTH)
        line(axs[2],"amp_v32","velocity amp V3/V2","String stability",1.0)
        line(axs[3],"rms_ge3","RMS gap err vs active h (m)","Spacing regulation")
        fig.suptitle(f"Gain sensitivity ({MODE}, seed {SEED}): is KGAIN=7 a defensible nominal value?",fontsize=12)
        fig.tight_layout(rect=[0,0,1,0.95])
        fn=os.path.join(outdir,"fig_gain_sensitivity.png"); fig.savefig(fn,dpi=150); plt.close(fig)
        print(f"  figure: {os.path.basename(fn)}")
    except Exception as e:
        print(f"  [note] plot skipped (matplotlib?): {e}  -- CSV written")
    return 0


if __name__=="__main__":
    try: sys.exit(main())
    except Exception:
        print("[FAIL] runtime"); print(traceback.format_exc()); sys.exit(1)