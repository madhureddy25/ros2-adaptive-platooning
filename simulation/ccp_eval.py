# -*- coding: utf-8 -*-
"""
ccp_eval.py  --  evaluation of the continuous comms-state time-gap policy (CCP, item 4) in the twin.

Sections (all deterministic: every episode carries its own seed-derived noise):
  --fidelity   twin vs the Chrono campaigns: CHRONO-8 v2 (4 modes x 5 links, seeds 301-320) and the original
               3-band RL Monte-Carlo (montecarlo_strategies_summary.csv, baseline vs marl, seeds 101-125)
  --matrix     the CHRONO-7 links (frozen channel, delay comp. on, seeds 301-320): fixed 0.5 s, CHRONO-6 law,
               3-band RL (as deployed: honours the law's larger gap), 3-band RL (pure), CCP
  --validation 512 held-out randomised episodes (the training distribution, seeds never used in training):
               safety parity with the reference link + all metrics; fixed gaps 0.5..1.2 s for the trade-off curve
  --stress     jitter, bursty loss, V2V blackout + hard brake inside it (ACC fallback on), time-varying link
  --figures    policy surface, an example trace (chattering vs smooth), matrix bars, trade-off curve, training curve
  (no flag = everything)
Outputs: results/ccp_eval_*.csv, results/ccp_eval_summary.json, figures/ccp_*.png

    python ccp_eval.py                      # ~4 min
    python ccp_eval.py --policy ccp_policy.json --matrix
The twin is the training ground; the Chrono runs (python run_mc_v2.py ccp, see PLATOON-X_Continuous_Policy.md)
are the result.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import time

import numpy as np

import ccp_twin as T

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")
FIG = os.path.join(HERE, "figures")
CASES = [("baseline", 0.10, 0.05, 500.0), ("moderate", 0.10, 0.05, 50.0), ("degraded", 0.10, 0.05, 20.0),
         ("severe", 0.10, 0.05, 10.0), ("high-delay", 0.20, 0.05, 10.0)]          # chrono_six_adaptive.CHRONO7_CASES


def load_policy(path):
    d = json.load(open(path))
    return T.CCP(np.array(d["theta"]), d.get("kind", "linear"), d.get("hidden", 6) or 6), d


def arms(ccp):
    return [T.FixedH(T.H0), T.Chrono6Law(), T.ThreeBand(T.MARL_TABLE, honour=True, name="3-band RL"),
            T.ThreeBand(T.MARL_TABLE, honour=False, name="3-band RL (pure)"), ccp]


def run_blocks(E, pols, comp=True, reference=False):
    """Simulate all policies on the same episodes; returns (list of per-policy metric dicts, reference or None)."""
    n = len(pols)
    if reference:
        res = T.simulate(T.with_reference(E, n), T.MultiPolicy([T.FixedH(T.H0)] + pols, E.B), comp=comp)
        return [T.split(res, E.B, j + 1) for j in range(n)], T.split(res, E.B, 0)
    res = T.simulate(T.tile(E, n), T.MultiPolicy(pols, E.B), comp=comp)
    return [T.split(res, E.B, j) for j in range(n)], None


def pct(x, q):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    return float(np.percentile(x, q)) if len(x) else float("nan")


def nanmean(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    return float(x.mean()) if len(x) else float("nan")


def write_csv(name, rows):
    if not rows:
        return
    os.makedirs(RES, exist_ok=True)
    p = os.path.join(RES, name)
    with open(p, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"  -> {os.path.relpath(p, HERE)}")


def summarise(m, name, extra=None):
    l2 = np.asarray(m["l2_32"], float)
    row = dict(policy=name, n=len(m["rms_own"]),
               rms_own_v3=round(float(m["rms_own2"].mean()), 3), rms_vs_law_v3=round(float(m["rms_law2"].mean()), 3),
               h_mean=round(float(m["h_mean"].mean()), 3), h_v3_mean=round(float(m["h2_mean"].mean()), 3),
               min_gap_clear=round(float(m["min_gap"].min()), 2), min_gap_clear_p5=round(pct(m["min_gap"], 5), 2),
               min_ttc_p5=round(pct(m["min_ttc"], 5), 2), tit_mean=round(float(m["tit"].mean()), 4),
               l2_v32_mean=round(nanmean(l2), 3), l2_v32_max=round(float(np.nanmax(l2)) if np.isfinite(l2).any() else float("nan"), 3),
               jerk_rms=round(float(m["rms_jerk"].mean()), 3), h_switch_per_s=round(float(m["h_tv"].mean()), 3),
               acc_fallback_frac=round(float(m["fb_frac"].mean()), 3), collisions=int(m["collision"].sum()))
    if extra:
        row.update(extra)
    return row


# ----------------------------------------------------------------------------- fidelity
def fidelity():
    print("\n[fidelity] twin vs Chrono")
    rows = []
    c8 = {}
    p8 = os.path.join(HERE, "chrono8_montecarlo_summary_v2.csv")
    if os.path.exists(p8):
        for r in csv.DictReader(open(p8)):
            c8[(r["case"], r["mode"])] = r
    for cname, d, l, rt in CASES:
        E = T.make_episodes(range(301, 321), "chrono", cond=(d, l, rt), fallback=False)
        for comp in (False, True):
            ms, _ = run_blocks(E, [T.FixedH(T.H0), T.Chrono6Law()], comp=comp)
            for m, mode in zip(ms, ("fixed", "adaptive")):
                mode = mode + ("+dc" if comp else "")
                ch = c8.get((cname, mode), {})
                rows.append(dict(case=cname, mode=mode,
                                 twin_rms_v3=round(float(m["rms_own2"].mean()), 3),
                                 chrono_rms_v3=round(float(ch.get("rms_ge3_mean", "nan")), 3),
                                 twin_min_gap=round(float((m["min_gap"] + T.LV).mean()), 2),
                                 chrono_min_gap=round(float(ch.get("min_gap_w_mean", "nan")), 2),
                                 twin_min_ttc_p5=round(pct(m["min_ttc"], 5), 2),
                                 chrono_min_ttc_p5=round(float(ch.get("min_ttc_w_p5", "nan")), 2),
                                 twin_l2_v32=round(nanmean(m["l2_32"]), 3),
                                 chrono_l2_v32=round(float(ch.get("l2_v32_mean", "nan")), 3),
                                 twin_h3=round(float(m["h2_mean"].mean()), 3), chrono_h3=round(float(ch.get("h3_mean", "nan")), 3),
                                 twin_coll=int(m["collision"].sum()), chrono_coll=ch.get("collisions", "")))
    for r in rows:
        print(f"  {r['case']:10s} {r['mode']:12s} rms {r['twin_rms_v3']:.2f}/{r['chrono_rms_v3']:.2f}  "
              f"minGap {r['twin_min_gap']:5.1f}/{r['chrono_min_gap']:5.1f}  TTCp5 {r['twin_min_ttc_p5']:5.1f}/{r['chrono_min_ttc_p5']:5.1f}  "
              f"L2 {r['twin_l2_v32']:.3f}/{r['chrono_l2_v32']:.3f}  h3 {r['twin_h3']:.2f}/{r['chrono_h3']:.2f}   (twin/Chrono)")
    write_csv("ccp_eval_fidelity.csv", rows)
    # the original 3-band RL campaign (rms vs the ACTIVE h of the harness = the law's h)
    rows2 = []
    pm = os.path.join(HERE, "montecarlo_strategies_summary.csv")
    cm = {}
    if os.path.exists(pm):
        for r in csv.DictReader(open(pm)):
            cm[(r["strategy"], r["case"])] = r
    for cname, d, l, rt in CASES:
        E = T.make_episodes(range(101, 126), "chrono", cond=(d, l, rt), fallback=False)
        ms, _ = run_blocks(E, [T.Chrono6Law(), T.ThreeBand(T.MARL_TABLE, honour=True)], comp=True)
        for m, strat in zip(ms, ("baseline", "marl")):
            ch = cm.get((strat, cname), {})
            rows2.append(dict(case=cname, strategy=strat, twin_rms_vs_active_h=round(float(m["rms_law2"].mean()), 3),
                              chrono_rms_vs_active_h=round(float(ch.get("rms_mean", "nan")), 3),
                              twin_h_switch_per_s=round(float(m["h_tv"].mean()), 2)))
    for r in rows2:
        print(f"  3-band check {r['case']:10s} {r['strategy']:8s} rms(active h) twin {r['twin_rms_vs_active_h']:.2f}  "
              f"Chrono {r['chrono_rms_vs_active_h']:.2f}   h switching {r['twin_h_switch_per_s']:.1f} s/s")
    write_csv("ccp_eval_fidelity_3band.csv", rows2)
    return rows, rows2


# ----------------------------------------------------------------------------- CHRONO-7 matrix
def matrix(ccp):
    print("\n[matrix] CHRONO-7 links, frozen channel, delay compensation on, seeds 301-320")
    rows = []
    for cname, d, l, rt in CASES:
        E = T.make_episodes(range(301, 321), "chrono", cond=(d, l, rt), fallback=False)
        pols = arms(ccp)
        ms, _ = run_blocks(E, pols, comp=True)
        for m, p in zip(ms, pols):
            rows.append(summarise(m, p.name, dict(case=cname, delay_ms=d * 1000, rate_hz=rt, loss_pct=l * 100)))
    for r in rows:
        print(f"  {r['case']:10s} {r['policy']:17s} rms(own) {r['rms_own_v3']:.2f}  h {r['h_v3_mean']:.2f}  "
              f"minGap {r['min_gap_clear']:5.1f}  TTCp5 {r['min_ttc_p5']:5.1f}  L2 {r['l2_v32_mean']:.3f}  "
              f"h-switch {r['h_switch_per_s']:5.2f} s/s  jerk {r['jerk_rms']:.2f}  coll {r['collisions']}")
    write_csv("ccp_eval_matrix.csv", rows)
    return rows


# ----------------------------------------------------------------------------- held-out validation
VAL_FIXED = (0.5, 0.6, 0.65, 0.7, 0.8, 1.0, 1.2)


def validation(ccp, n_eps=512, chunk=128):
    print(f"\n[validation] {n_eps} held-out randomised episodes (training distribution, seeds 900000+)")
    pols = [T.FixedH(h) for h in VAL_FIXED] + [T.Chrono6Law(), T.ThreeBand(T.MARL_TABLE, honour=False, name="3-band RL (pure)"), ccp]
    acc = {p.name: [] for p in pols}
    refs = []
    fam_all, q_all = [], []
    for c0 in range(0, n_eps, chunk):
        E = T.make_episodes(range(900000 + c0, 900000 + c0 + chunk), "train")
        ms, ref = run_blocks(E, pols, comp=True, reference=True)
        refs.append(ref)
        fam_all.append(np.array([m["fb"] for m in E.meta]))
        k0 = int(E.t_eval0 / T.DT)
        q_all.append(np.digitize(E.feats[:, 1, k0:, 0].mean(axis=1), [0.08, 0.14, 0.20]))
        for m, p in zip(ms, pols):
            acc[p.name].append(m)
        print(f"  chunk {c0 // chunk + 1}/{math.ceil(n_eps / chunk)} done", flush=True)
    cat = lambda lst: {k: np.concatenate([d[k] for d in lst]) for k in lst[0]}
    ref = cat(refs)
    fam = np.concatenate(fam_all)
    q = np.concatenate(q_all)
    rows, J = [], {}
    for p in pols:
        m = cat(acc[p.name])
        x = T.parity_terms(m, ref)
        Jp = T.parity_cost(m, ref)
        J[p.name] = Jp
        rows.append(summarise(m, p.name, dict(
            cost=round(float(Jp.mean()), 4), cost_se=round(float(Jp.std() / math.sqrt(len(Jp))), 4),
            cost_frozen_links=round(float(Jp[~fam].mean()), 4), cost_packet_links=round(float(Jp[fam].mean()), 4),
            tit_excess=round(float(x["tit_x"].mean()), 4), tit_excess_max=round(float(x["tit_x"].max()), 3),
            gap_shortfall_mean=round(float(x["gap_x"].mean()), 3), gap_shortfall_max=round(float(x["gap_x"].max()), 2),
            gap_shortfall_n_over_1m=int((x["gap_x"] > 1.0).sum()), l2_excess=round(float(x["l2_x"].mean()), 4),
            **{f"h_mean_age_{nm}": round(float(m["h_mean"][q == i].mean()), 3) for i, nm in
               enumerate(("lt80ms", "80to140ms", "140to200ms", "gt200ms")) if (q == i).any()})))
    ccp_name = ccp.name
    for r in rows:
        dJ = J[ccp_name] - J[r["policy"]]
        r["paired_dcost_ccp_minus_this"] = round(float(dJ.mean()), 4)
        r["paired_dcost_se"] = round(float(dJ.std() / math.sqrt(len(dJ))), 4)
    rows.append(summarise(ref, "reference link (0.1 s, 500 Hz) at 0.5 s"))
    for r in rows:
        if "cost" in r:
            print(f"  {r['policy']:17s} cost {r['cost']:.3f}±{r['cost_se']:.3f}  (CCP - this {r['paired_dcost_ccp_minus_this']:+.3f}"
                  f"±{r['paired_dcost_se']:.3f})  h {r['h_mean']:.3f}  rms {r['rms_own_v3']:.2f}  TITx {r['tit_excess']:.4f}  "
                  f"gap shortfall mean {r['gap_shortfall_mean']:.3f} max {r['gap_shortfall_max']:.2f} m  minGap {r['min_gap_clear']:.1f}  "
                  f"h-switch {r['h_switch_per_s']:.3f}  coll {r['collisions']}")
        else:
            print(f"  {r['policy']:17s} minGap {r['min_gap_clear']:.1f}  TIT {r['tit_mean']:.4f}  rms {r['rms_own_v3']:.2f}")
    write_csv("ccp_eval_validation.csv", rows)
    return rows


# ----------------------------------------------------------------------------- stress tests
def stress(ccp, seeds=range(501, 521)):
    print("\n[stress] jitter / bursty loss / blackout + hard brake / time-varying link (20 seeds each)")
    pols = [T.FixedH(T.H0), T.Chrono6Law(), T.ThreeBand(T.MARL_TABLE, honour=False, name="3-band RL (pure)"), ccp]
    tests = []
    for jit in (0.0, 0.05, 0.10, 0.15):
        tests.append(("jitter", f"20 Hz, 0.1 s, 5 % loss, jitter {jit:.2f} s", "link",
                      dict(segs=[(0.0, 20.0, 0.10, 0.05, 1.0, jit)]), False))
    for loss, burst in ((0.10, 1.0), (0.10, 4.0), (0.20, 4.0), (0.30, 4.0)):
        tests.append(("bursty loss", f"10 Hz, 0.1 s, loss {loss:.0%}, mean burst {burst:.0f} packets", "link",
                      dict(segs=[(0.0, 10.0, 0.10, loss, burst, 0.0)]), False))
    for bd in (1.0, 2.0, 3.0, 5.0):
        tests.append(("blackout + brake", f"{bd:.0f} s blackout at 20 s, leader brakes 8 m/s 0.5 s into it, ACC fallback",
                      "stress", dict(blackout=(20.0, bd), brake_offset=0.5, brake_depth=8.0,
                                     segs=[(0.0, 10.0, 0.10, 0.05, 1.0, 0.0)]), True))
    tests.append(("time-varying", "500 Hz 0.05 s -> (15 s) 10 Hz 0.2 s 20 % bursty loss -> (35 s) 500 Hz", "link",
                  dict(segs=[(0.0, 500.0, 0.05, 0.0, 1.0, 0.0), (15.0, 10.0, 0.20, 0.20, 4.0, 0.0),
                             (35.0, 500.0, 0.05, 0.0, 1.0, 0.0)]), False))
    rows = []
    for fam, label, prof, cond, fb in tests:
        E = T.make_episodes(seeds, prof, cond=cond, fallback=fb)
        ms, ref = run_blocks(E, pols, comp=True, reference=True)
        for m, p in zip(ms, pols):
            x = T.parity_terms(m, ref)
            rows.append(summarise(m, p.name, dict(test=fam, condition=label,
                                                  gap_shortfall_max=round(float(x["gap_x"].max()), 2),
                                                  tit_excess=round(float(x["tit_x"].mean()), 4),
                                                  cost=round(float(T.parity_cost(m, ref).mean()), 3))))
    for r in rows:
        print(f"  {r['test']:16s} {r['condition'][:46]:46s} {r['policy']:17s} h {r['h_mean']:.2f} rms {r['rms_own_v3']:.2f} "
              f"minGap {r['min_gap_clear']:5.1f} TTCp5 {r['min_ttc_p5']:5.1f} TITx {r['tit_excess']:.3f} "
              f"short {r['gap_shortfall_max']:.2f}  h-sw {r['h_switch_per_s']:.2f} coll {r['collisions']}")
    write_csv("ccp_eval_stress.csv", rows)
    return rows


# ----------------------------------------------------------------------------- figures
def figures(ccp, doc, matrix_rows=None, val_rows=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(FIG, exist_ok=True)
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    C = {"fixed 0.5 s": "#7f7f7f", "CHRONO-6 law": "#1f77b4", "3-band RL": "#d62728", "3-band RL (pure)": "#ff9896",
         ccp.name: "#2ca02c"}
    # F1: policy surface
    am = np.linspace(0.0, 0.45, 91)
    sd = np.linspace(0.0, 0.12, 61)
    A, S = np.meshgrid(am, sd)
    f = np.stack([A, A + 2.0 * S + 0.05, S, np.full_like(A, 0.10)], axis=-1)
    H = ccp.h_of(f)
    law = np.clip(T.H0 + T.KGAIN * (A - T.S0), T.H0, T.HMAX)
    law = np.where(A + 2.0 * S + 0.05 > T.PEAK_THRESH, T.HMAX, law)
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.0), sharey=True)
    for a_, Z, ttl in ((ax[0], law, "CHRONO-6 law (hand-tuned)"), (ax[1], H, "CCP (learned)")):
        cs = a_.contourf(A * 1000, S * 1000, Z, levels=np.linspace(0.5, 1.2, 15), cmap="viridis")
        a_.set_title(ttl)
        a_.set_xlabel("mean information age (ms)")
    ax[0].set_ylabel("information-age spread (std, ms)")
    fig.colorbar(cs, ax=ax, label="target time gap h* (s)")
    fig.suptitle("Target time gap over the comms state (peak age = mean + 2 std + 50 ms, arrival gap 0.1 s)", fontsize=10)
    fig.savefig(os.path.join(FIG, "ccp_policy_surface.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)
    # F2: example trace on the 'degraded' link (20 Hz): 3-band chatters, CCP smooth
    E = T.make_episodes([301], "chrono", cond=(0.10, 0.05, 20.0), fallback=False)
    pols = [T.Chrono6Law(), T.ThreeBand(T.MARL_TABLE, honour=False, name="3-band RL (pure)"), ccp]
    res = T.simulate(T.tile(E, 3), T.MultiPolicy(pols, 1), record=True)
    t = E.t
    fig = plt.figure(figsize=(10.5, 7.2))
    gs = fig.add_gridspec(3, 1, height_ratios=[1.1, 0.8, 1.2], hspace=0.38)
    ax0, ax1, ax2 = fig.add_subplot(gs[0]), fig.add_subplot(gs[1]), fig.add_subplot(gs[2])
    h3b = res["rec"]["h2"][1]
    ax0.fill_between(t, 0.5, 0.8, where=h3b > 0.65, color=C["3-band RL (pure)"], alpha=0.22, lw=0, step="mid",
                     label="3-band RL: switching 0.5 <-> 0.8 s (zoom below)")
    for j in (0, 2):
        ax0.plot(t, res["rec"]["h2"][j], color=C[pols[j].name], lw=2.0, label=pols[j].name)
    ax0.set_ylabel("time gap h of V3 (s)")
    ax0.set_xlim(20, 64)
    ax0.set_ylim(0.45, 1.0)
    ax0.legend(loc="upper left", frameon=False, ncol=3, fontsize=8.5)
    ax0.set_title("Degraded link (20 Hz, 0.1 s delay, 5 % loss), seed 301, twin")
    z0, z1 = 40.0, 41.5
    m = (t >= z0) & (t <= z1)
    ax1.step(t[m], h3b[m], where="post", color=C["3-band RL (pure)"], lw=1.2, label="3-band RL")
    ax1.plot(t[m], res["rec"]["h2"][2][m], color=C[ccp.name], lw=2.0, label=ccp.name)
    ax1b = ax1.twinx()
    ax1b.plot(t[m], res["rec"]["age2"][1][m] * 1000, color="0.55", lw=0.9)
    ax1b.axhline(120, color="0.55", ls=":", lw=0.9)
    ax1b.set_ylabel("info age (ms)", color="0.45")
    ax1.set_ylabel("h (s)")
    ax1.set_title(f"zoom {z0:.0f}-{z1:.1f} s: the 3-band policy follows the 50-ms age sawtooth across its 120-ms band edge",
                  fontsize=9)
    for j in (0, 1, 2):
        ax2.plot(t, res["rec"]["e2"][j], color=C[pols[j].name], lw=0.7 if j == 1 else 1.8,
                 alpha=0.7 if j == 1 else 1.0, label=pols[j].name)
    ax2.set_ylabel("spacing error V3 (m)")
    ax2.set_xlabel("time (s)")
    ax2.set_xlim(20, 64)
    ax2.legend(loc="upper left", frameon=False, ncol=3, fontsize=8.5)
    fig.savefig(os.path.join(FIG, "ccp_example_trace.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)
    # F3: matrix bars
    if matrix_rows:
        pol_names = [p.name for p in arms(ccp)]
        cases = [c[0] for c in CASES]
        fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
        for k, (key, lab) in enumerate((("rms_own_v3", "RMS spacing error V3 (m)"), ("h_v3_mean", "mean time gap V3 (s)"),
                                        ("h_switch_per_s", "time-gap switching (s per s)"))):
            for j, pn in enumerate(pol_names):
                vals = [next(r[key] for r in matrix_rows if r["case"] == c and r["policy"] == pn) for c in cases]
                ax[k].bar(np.arange(len(cases)) + (j - 2) * 0.16, vals, 0.16, color=C[pn], label=pn)
            ax[k].set_xticks(range(len(cases)))
            ax[k].set_xticklabels(cases, rotation=20)
            ax[k].set_ylabel(lab)
        ax[2].set_yscale("symlog", linthresh=0.1)
        ax[0].legend(frameon=False, fontsize=8)
        fig.suptitle("CHRONO-7 links in the twin (delay compensation on, 20 seeds)", fontsize=10)
        fig.savefig(os.path.join(FIG, "ccp_matrix.png"), dpi=150, bbox_inches="tight")
        plt.close(fig)
    # F4: trade-off (capacity vs tracking and safety parity) on the held-out set
    if val_rows:
        fig, ax = plt.subplots(1, 3, figsize=(13.5, 4.0))
        fx = [r for r in val_rows if r["policy"].startswith("fixed") and "cost" in r]
        for a_, key, lab in ((ax[0], "rms_own_v3", "RMS spacing error V3 (m)"),
                             (ax[1], "gap_shortfall_mean", "mean min-gap shortfall vs reference (m)"),
                             (ax[2], "gap_shortfall_max", "worst min-gap shortfall vs reference (m)")):
            a_.plot([r["h_mean"] for r in fx], [r[key] for r in fx], "o-", color="0.55", label="fixed gaps 0.5 ... 1.2 s")
            for r in fx:
                a_.annotate(r["policy"].replace("fixed ", ""), (r["h_mean"], r[key]), textcoords="offset points",
                            xytext=(4, 4), fontsize=7.5, color="0.45")
            for r in val_rows:
                if r["policy"] in C and not r["policy"].startswith("fixed") and "cost" in r:
                    a_.plot(r["h_mean"], r[key], "s", ms=9, color=C[r["policy"]], label=r["policy"])
            a_.set_xlabel("mean time gap (s) - capacity")
            a_.set_ylabel(lab)
        ax[0].legend(frameon=False, fontsize=8)
        fig.suptitle("512 held-out randomised episodes: lower is better on every panel at the same mean gap", fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(FIG, "ccp_tradeoff.png"), dpi=150, bbox_inches="tight")
        plt.close(fig)
    # F5: training curve
    lp = os.path.join(RES, "ccp_train_log.csv")
    if os.path.exists(lp):
        L = list(csv.DictReader(open(lp)))
        g = [int(r["gen"]) for r in L]
        fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
        ax[0].plot(g, [float(r["J_mean_policy"]) for r in L], color="#2ca02c", label="policy (CMA-ES mean)")
        ax[0].plot(g, [float(r["J_median"]) for r in L], color="0.6", lw=0.8, label="population median")
        ax[0].set_xlabel("generation")
        ax[0].set_ylabel("cost on that generation's fresh episodes")
        ax[0].legend(frameon=False)
        ax[1].plot(g, [float(r["h_mean_policy"]) for r in L], color="#2ca02c")
        ax[1].set_xlabel("generation")
        ax[1].set_ylabel("mean time gap of the policy (s)")
        fig.savefig(os.path.join(FIG, "ccp_training.png"), dpi=150, bbox_inches="tight")
        plt.close(fig)
    print("  -> figures/ccp_policy_surface.png, ccp_example_trace.png, ccp_matrix.png, ccp_tradeoff.png, ccp_training.png")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", default=os.path.join(HERE, "ccp_policy.json"))
    for k in ("fidelity", "matrix", "validation", "stress", "figures"):
        ap.add_argument(f"--{k}", action="store_true")
    ap.add_argument("--val-eps", type=int, default=512)
    a = ap.parse_args()
    every = not any([a.fidelity, a.matrix, a.validation, a.stress, a.figures])
    ccp, doc = load_policy(a.policy)
    print(f"[ccp_eval] policy {os.path.basename(a.policy)}: theta {np.round(ccp.theta, 3).tolist()}  "
          f"closing rate {ccp.rate_dn:.3f} s/s")
    t0 = time.time()
    out = {}
    if every or a.fidelity:
        out["fidelity"], out["fidelity_3band"] = fidelity()
    if every or a.matrix or a.figures:
        out["matrix"] = matrix(ccp)
    if every or a.validation:
        out["validation"] = validation(ccp, a.val_eps)
    if every or a.stress:
        out["stress"] = stress(ccp)
    if every or a.figures:
        figures(ccp, doc, out.get("matrix"), out.get("validation"))
    sp = os.path.join(RES, "ccp_eval_summary.json")
    old = json.load(open(sp)) if os.path.exists(sp) else {}
    old.update(out)
    old["policy"] = dict(file=os.path.basename(a.policy), theta=ccp.theta.tolist(), rate_dn=ccp.rate_dn,
                         trained=doc.get("trained"))
    old["date"] = time.strftime("%Y-%m-%d %H:%M")
    json.dump(old, open(sp, "w"), indent=1)
    print(f"\n[ccp_eval] done in {time.time() - t0:.0f} s  -> results/ccp_eval_summary.json")


if __name__ == "__main__":
    main()
