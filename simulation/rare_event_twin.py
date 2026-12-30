# -*- coding: utf-8 -*-
"""
rare_event_twin.py  --  item 6: rare-event safety evidence toward 1e-6 with the validated twin (ccp_twin.py).

Chrono is too slow for 10^6 runs (the 2000-run importance-sampling campaign took ~15 h). The vectorised twin runs
the same platoon (identified Chrono plant, frozen CACC law + CHRONO-6 law or the learned ccp policy, delay
compensation, the ACC fallback in its +acc / +acc2 / +acc3 versions) at ~25 runs/s per CPU core, so millions of
runs fit in a night on a PC. Commands:

  verify      offline tests: the estimator recovers a known synthetic probability; a seed gives the same sample in
              any batch (exact resume); weights average ~1 and never exceed their analytic supremum; links are
              stratified exactly (40 % severe, 20 % each high-delay / degraded / moderate); the run order keeps a
              partial file stratified and summaries post-stratify whatever is on file (fix of 2026-11-30).
  calibrate   replicate the 240 Chrono blackout + hard-brake runs (stress / stress-early, fallback none / +acc / +acc2
              / +acc3, CHRONO-6 law and ccp) in the twin and compare minimum clear gaps and collisions. Gives the
              margin delta by which the twin may be optimistic: a twin run counts as SAFE only if its minimum clear
              gap stays above delta (conservative transfer to Chrono).
  estimate    Monte Carlo over the hazard model (blackout length L, brake depth dV, brake timing, blackout start,
              link, per-car actuator lag and brake gain). Default: samples from a proposal tilted into the long-
              blackout / deep-brake tail, weighted back to the nominal model (importance sampling). --nominal: plain
              Monte Carlo from the nominal model (weights 1). One row per run, resumable (Ctrl+C safe).
  summary     estimates, zero-event bounds and an extreme-value (GPD) fit of the margin tail. --muL / --muDV
              re-weight a tilted file to another nominal model (sensitivity, no new runs).
  worst       cross-entropy adversarial search for the hardest hazard (falsification, bounds nothing);
              --no-spread searches with the identified plant (identical cars, as in Chrono). The closest cases go
              to results/rare_event_twin_worst_*.json for chrono_rare_replay.py (re-runs them in Chrono).

Zero-event bounds (95 %, rule of three): with N runs and no failure,
  nominal sampling        P <= 3 / N                    (holds wherever the failure set is)       -> N = 3.0e6 for 1e-6
  tilted proposal         P <= 3 / N x sup(weight)      (sup = 6.19 for this proposal)             -> N = 1.9e7 for 1e-6
so the assumption-free 1e-6 statement comes from --nominal runs; the tilted runs explore the tail (deep brakes, long
blackouts) where any failure would be, give the GPD fit, and estimate P whenever events occur.

    python rare_event_twin.py verify
    python rare_event_twin.py calibrate                                              # ~1 min
    python rare_event_twin.py estimate --arm acc3 --policy law --n 3000000 --nominal --jobs 8
    python rare_event_twin.py estimate --arm acc3 --policy law --n 500000 --jobs 8   # tilted (tail + EVT)
    python rare_event_twin.py summary  --arm acc3 --policy law --muL 3 --muDV 6      # sensitivity
    python rare_event_twin.py worst    --arm acc3 --policy ccp --pop 400 --iters 20 --jobs 8
Outputs: results/rare_event_twin_<arm>_<policy>[_nominal].csv (+ _summary.json), results/rare_event_twin_worst_*.json
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ccp_twin as T          # noqa: E402

CONTACT_CC = 4.6                                # centre-to-centre contact in Chrono (vehicle length)
ARM_OPTS = {
    "none": (False, {}),
    "acc": (True, {}),
    "acc2": (True, dict(fb_release="fresh", acc_h0=1.0, xcheck=True, guard=True, fb_trigger="confirm")),
    "acc3": (True, dict(fb_release="fresh", acc_h0=1.0, xcheck=True, guard=True, fb_trigger="confirm",
                        xc_fresh=True, pos_corr=True)),
}
LINKS = {"severe": (0.10, 0.05, 10.0), "high-delay": (0.20, 0.05, 10.0), "degraded": (0.10, 0.05, 20.0),
         "moderate": (0.10, 0.05, 50.0)}


def policy(name):
    if name == "law":
        return T.Chrono6Law()
    th = np.array(json.load(open(os.path.join(HERE, "ccp_policy.json")))["theta"])
    return T.CCP(th)


# ----------------------------------------------------------------------------------------------- episodes
def build(rows, link):
    """Episodes replicating chrono_six_adaptive stress runs: per-seed leader dips + spawn jitter (the 'chrono'
    profile, identical formula), plus the leader brake dip (blackout start + offset, 4 s, depth dV) and a full V2V
    blackout on the frozen channel. rows: dicts with seed, b0, L, off, dV and optionally tau (3,), gbrk (3,)."""
    seeds = [int(r["seed"]) for r in rows]
    E = T.make_episodes(seeds, "chrono", cond=link, fallback=True)
    delay, loss, rate = link
    every = max(1, int(round(1.0 / (rate * T.DT))))
    t = E.t
    for b, r in enumerate(rows):
        dips = list(E.meta[b]["dips"]) + [(float(r["b0"]) + float(r["off"]), 4.0, float(r["dV"]))]
        v = np.where(t < 19.0, np.maximum(0.0, T.CRUISE * (t - 1.0) / 18.0), T.CRUISE + T._cos_dips(t, dips))
        E.vtgt[b] = np.maximum(0.0, v)
        rng = np.random.default_rng([int(r["seed"]) & 0x7FFFFFFF, 6, 1])
        for s in (0, 1):
            E.gen[b, s] = T._held_frozen(E.K, every, delay, loss, rng, [(float(r["b0"]), float(r["L"]))])
        if "tau" in r:
            E.tau[b] = r["tau"]
        if "gbrk" in r:
            E.gbrk[b] = r["gbrk"]
        E.t_dist0[b] = min(d[0] for d in dips)
    F = T.features_from_gen(E.gen.reshape(E.B * 2, E.K), warm=False)
    E.feats = F.reshape(E.B, 2, E.K, 4)
    return E


def run(rows, arm, pol_name, link):
    fb, opts = ARM_OPTS[arm]
    E = build(rows, link)
    E.fallback = fb
    E.fb_ep[:] = fb
    r = T.simulate(E, policy(pol_name), **opts)
    return dict(min_clear=r["min_gap"], collision=r["collision"].astype(bool), min_ttc=r["min_ttc"],
                fb_frac=r["fb_frac"])


# ----------------------------------------------------------------------------------------------- calibration
def _chrono_rows():
    out = []
    for camp, off, n in (("stress", 0.3, 20), ("stress-early", -0.5, 10)):
        for pol, suf in (("law", ""), ("ccp", "_ccp")):
            for fn, arms in ((f"envelope_study_runs_{camp}_v3_arms-dcacc-dcacc2{suf}_upg_v1_seeds301.csv",
                              {"adaptive+dc": "none", "adaptive+dc+acc": "acc", "adaptive+dc+acc2": "acc2"}),
                             (f"envelope_study_runs_{camp}_v3_arms-dcacc3{suf}_ref_v1_seeds301.csv",
                              {"adaptive+dc+acc3": "acc3"})):
                p = os.path.join(HERE, fn)
                if not os.path.exists(p):
                    continue
                for r in csv.DictReader(open(p)):
                    if r["arm"] not in arms:
                        continue
                    out.append(dict(campaign=camp, policy=pol, arm=arms[r["arm"]], seed=int(r["seed"]),
                                    b0=float(r["blackout_start"]), L=float(r["blackout_len"]), off=off, dV=8.0,
                                    chrono_collision=r["collision"] == "True",
                                    chrono_min_clear=min(float(r["min_gap12_w"]), float(r["min_gap23_w"])) - CONTACT_CC))
    return out


def calibrate(out_csv=None):
    rows = _chrono_rows()
    if not rows:
        print("no Chrono stress files found (envelope_study_runs_stress*_upg_v1 / _ref_v1)")
        return None
    t0 = time.time()
    res = []
    groups = {}
    for r in rows:
        groups.setdefault((r["policy"], r["arm"]), []).append(r)
    for (pol, arm), rs in groups.items():
        o = run(rs, arm, pol, LINKS["severe"])
        for r, mc, col in zip(rs, o["min_clear"], o["collision"]):
            res.append(dict(r, twin_min_clear=float(mc), twin_collision=bool(col)))
    out_csv = out_csv or os.path.join(HERE, "results", "rare_event_twin_calibration.csv")
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    with open(out_csv, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(res[0].keys()))
        w.writeheader()
        w.writerows(res)
    print(f"{len(res)} Chrono runs replicated in the twin in {time.time() - t0:.0f} s -> {os.path.relpath(out_csv, HERE)}")
    print(f"{'policy':6s} {'arm':5s} {'n':>3s} | {'collisions Chrono/twin':>22s} | {'min clear worst C/T':>20s} | "
          f"twin - Chrono (m): median, p95 of optimism, max")
    summ = {}
    for (pol, arm) in sorted(groups):
        g = [x for x in res if x["policy"] == pol and x["arm"] == arm]
        d = np.array([x["twin_min_clear"] - x["chrono_min_clear"] for x in g])
        cc = sum(x["chrono_collision"] for x in g)
        tc = sum(x["twin_collision"] for x in g)
        both = sum(x["chrono_collision"] == x["twin_collision"] for x in g)
        wc = min(x["chrono_min_clear"] for x in g)
        wt = min(x["twin_min_clear"] for x in g)
        summ[f"{pol}/{arm}"] = dict(n=len(g), chrono_collisions=cc, twin_collisions=tc, agree=both,
                                    worst_chrono=wc, worst_twin=wt, median_diff=float(np.median(d)),
                                    p95_diff=float(np.percentile(d, 95)), max_diff=float(d.max()),
                                    min_diff=float(d.min()))
        print(f"{pol:6s} {arm:5s} {len(g):3d} | {cc:10d} / {tc:<9d} | {wc:9.2f} / {wt:<8.2f} | "
              f"{np.median(d):+.2f}, {np.percentile(d, 95):+.2f}, {d.max():+.2f}   (outcome agrees {both}/{len(g)})")
    fb = [x for x in res if x["arm"] != "none"]
    d_fb = np.array([x["twin_min_clear"] - x["chrono_min_clear"] for x in fb])
    delta = float(math.ceil(max(0.0, d_fb.max()) * 2.0) / 2.0)     # worst optimism with a fallback, rounded up
    summ["delta_m"] = delta
    summ["note"] = ("delta = largest twin-minus-Chrono minimum clear gap over the runs WITH a fallback, rounded up to "
                    "0.5 m; a twin run counts as safe only if its minimum clear gap exceeds delta")
    json.dump(summ, open(os.path.join(HERE, "results", "rare_event_twin_calibration.json"), "w"), indent=1)
    print(f"margin delta (fallback arms, worst twin optimism rounded up): {delta:.1f} m")
    return summ


# ----------------------------------------------------------------------------------------------- hazard model
NOMINAL = dict(muL=1.5, L=(0.3, 12.0), muDV=3.0, DV=(0.0, 20.0))      # truncated exponentials (tail = rare)
PROPOSAL = dict(muL=4.0, muDV=8.0)                                     # tilted into the tail, same supports
OFF = (-1.0, 2.0)            # brake onset relative to the blackout start (s), uniform, not tilted
B0 = (30.0, 50.0)            # blackout start (s), uniform
LINK_P = {"severe": 0.4, "high-delay": 0.2, "degraded": 0.2, "moderate": 0.2}
LINK_OF = ("severe", "severe", "high-delay", "degraded", "moderate")   # link of seed s = LINK_OF[s % 5]:
#   proportional stratification (exactly LINK_P over every 5 consecutive seeds) and one link per batch, which
#   lets the twin vectorise a whole batch (about 3x faster than mixed-link batches).
TAU = (0.03, 0.15)           # actuator lag spread of each car (s), uniform (the twin's domain randomisation)
GBRK = (1.40, 1.80)          # brake gain spread of each car (lets the leader out-brake a follower), uniform
RNG_SEED = 20261130
SEED_BASE = {True: 1_000_000, False: 20_000_000}   # tilted / nominal runs use disjoint seeds (independent evidence)


def _texp_pdf(x, mean, lo, hi):
    lam = 1.0 / mean
    z = math.exp(-lam * lo) - math.exp(-lam * hi)
    return np.where((x >= lo) & (x <= hi), lam * np.exp(-lam * x) / z, 0.0)


def _texp_sample(rng, mean, lo, hi, n):
    lam = 1.0 / mean
    a, b = math.exp(-lam * lo), math.exp(-lam * hi)
    return -np.log(a - rng.random(n) * (a - b)) / lam


def weight(L, dV, muL=None, muDV=None):
    """Importance weight nominal / proposal of a (blackout length, brake depth) pair (other parameters untilted).
    muL / muDV: an alternative nominal (sensitivity) - the tilted samples are simply re-weighted, no new runs."""
    muL = NOMINAL["muL"] if muL is None else muL
    muDV = NOMINAL["muDV"] if muDV is None else muDV
    return (_texp_pdf(L, muL, *NOMINAL["L"]) / _texp_pdf(L, PROPOSAL["muL"], *NOMINAL["L"])
            * _texp_pdf(dV, muDV, *NOMINAL["DV"]) / _texp_pdf(dV, PROPOSAL["muDV"], *NOMINAL["DV"]))


def w_sup(muL=None, muDV=None):
    """Supremum of the weight: each ratio of two truncated exponentials is monotone, so it is at a support end."""
    return max(float(weight(np.array(a), np.array(b), muL, muDV)) for a in NOMINAL["L"] for b in NOMINAL["DV"])


W_SUP = w_sup()


def draw_seeds(seeds, tilted=True):
    """One hazard sample per seed, from its own random stream (a seed always gives the same sample, whatever the
    batching - so interrupted runs resume exactly). Returns dicts with the importance weight w (1 if nominal)."""
    mL = PROPOSAL["muL"] if tilted else NOMINAL["muL"]
    mD = PROPOSAL["muDV"] if tilted else NOMINAL["muDV"]
    rows = []
    for s in seeds:
        rng = np.random.default_rng([RNG_SEED, int(s), int(bool(tilted))])
        L = float(_texp_sample(rng, mL, *NOMINAL["L"], 1)[0])
        dV = float(_texp_sample(rng, mD, *NOMINAL["DV"], 1)[0])
        rows.append(dict(seed=int(s), L=L, dV=dV, off=float(rng.uniform(*OFF)), b0=float(rng.uniform(*B0)),
                         link=LINK_OF[int(s) % 5], w=float(weight(np.array(L), np.array(dV))) if tilted else 1.0,
                         tau=rng.uniform(*TAU, 3), gbrk=rng.uniform(*GBRK, 3)))
    return rows


def draw(n, seed0, tilted=True):
    return draw_seeds(range(seed0, seed0 + n), tilted)


# ----------------------------------------------------------------------------------------------- estimation
FIELDS = ["seed", "L", "dV", "off", "b0", "link", "w", "tau0", "tau1", "tau2", "gbrk0", "gbrk1", "gbrk2", "collision",
          "min_clear", "min_ttc", "fb_frac"]


def _batch(task):
    rows, arm, pol = task
    out = []
    for lk in sorted({r["link"] for r in rows}):
        rs = [r for r in rows if r["link"] == lk]
        o = run(rs, arm, pol, LINKS[lk])
        for r, c, m, tt, f in zip(rs, o["collision"], o["min_clear"], o["min_ttc"], o["fb_frac"]):
            out.append(dict(seed=r["seed"], L=round(r["L"], 4), dV=round(r["dV"], 4), off=round(r["off"], 3),
                            b0=round(r["b0"], 2), link=lk, w=r["w"],
                            **{f"{k}{j}": (round(float(r[k][j]), 4) if k in r else "")
                               for k in ("tau", "gbrk") for j in range(3)},
                            collision=int(c), min_clear=round(float(m), 3),
                            min_ttc=round(float(tt), 3) if np.isfinite(tt) else "", fb_frac=round(float(f), 4)))
    return out


def _seed_task(task):
    seeds, tilted, arm, pol = task
    return _batch((draw_seeds(seeds, tilted), arm, pol))


def _schedule(todo, batch):
    """One-link batches in LINK_OF order per round (severe twice), so any prefix of the task list - a partial run -
    keeps the LINK_P shares to within one round (5 batches). (Until 2026-11-30 the round visited each link once:
    complete files were exact, but a partial file held 25 % of each link instead of 40/20/20/20 - summaries now
    post-stratify, see _link_factors.)"""
    by_link = {}
    for s in todo:
        by_link.setdefault(LINK_OF[s % 5], []).append(s)
    chunks = {lk: [v[i:i + batch] for i in range(0, len(v), batch)] for lk, v in by_link.items()}
    tasks = []
    while any(chunks.values()):
        for lk in LINK_OF:
            if chunks.get(lk):
                tasks.append(chunks[lk].pop(0))
    return tasks


def _link_factors(rows):
    """Post-stratification: factor LINK_P[k] / (share of link k on file) per row. Exactly 1 for a complete file
    (the seeds stratify the links exactly), so complete results are unchanged; a partial file is re-weighted to the
    nominal link mix. Returns (factor per row, factor per link, links with no runs)."""
    from collections import Counter
    n = len(rows)
    cnt = Counter(r["link"] for r in rows)
    fac = {k: (LINK_P[k] / (cnt[k] / n) if cnt[k] else 0.0) for k in LINK_P}
    return np.array([fac[r["link"]] for r in rows]), fac, [k for k in LINK_P if not cnt[k]]


def out_path(arm, pol, tilted=True):
    return os.path.join(HERE, "results", f"rare_event_twin_{arm}_{pol}{'' if tilted else '_nominal'}.csv")


def _read_clean(path):
    """Rows on file that are complete and unique by seed (an interrupted write can leave a partial last line)."""
    good, seen, bad = [], set(), 0
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            try:
                ok = all(r.get(k) not in (None,) for k in FIELDS) and r["link"] in LINKS
                s = int(r["seed"])
                float(r["min_clear"]), float(r["w"]), int(r["collision"])
            except (TypeError, ValueError, KeyError):
                ok = False
            if not ok or s in seen:
                bad += 1
                continue
            seen.add(s)
            good.append(r)
    return good, seen, bad


def estimate(arm, pol, n, jobs=1, batch=300, tilted=True, seed_base=None, path=None):
    """Runs seeds seed_base .. seed_base+n-1 (one hazard sample each). Resumable: seeds already on file are skipped,
    so Ctrl+C at any time loses at most the batches in flight; a damaged last line is dropped on the next start."""
    seed_base = SEED_BASE[bool(tilted)] if seed_base is None else seed_base
    path = path or out_path(arm, pol, tilted)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    done = set()
    if os.path.exists(path):
        good, done, bad = _read_clean(path)
        if bad:                                   # rewrite the file without the damaged / duplicate rows
            tmp = path + ".tmp"
            with open(tmp, "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=FIELDS, extrasaction="ignore")
                w.writeheader()
                w.writerows(good)
            os.replace(tmp, path)
            print(f"   dropped {bad} damaged/duplicate row(s) from {os.path.basename(path)}")
    todo = [s for s in range(seed_base, seed_base + n) if s not in done]
    print(f"[{arm}/{pol}] {len(done)} runs on file, {len(todo)} to go ({'tilted proposal' if tilted else 'nominal'}, "
          f"seeds {seed_base}..{seed_base + n - 1})", flush=True)
    if not todo:
        return path
    tasks = [(c, tilted, arm, pol) for c in _schedule(todo, batch)]   # proportional rounds: partial files stratified
    new = not os.path.exists(path)
    t0 = time.time()
    n_ok = 0
    with open(path, "a", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        if new:
            w.writeheader()

        def consume(it):
            nonlocal n_ok
            for rows in it:
                w.writerows(rows)
                fh.flush()
                n_ok += len(rows)
                el = time.time() - t0
                rate = n_ok / max(el, 1e-9)
                print(f"   {len(done) + n_ok}/{n} runs  {el / 60:.1f} min  ({rate:.0f} runs/s, "
                      f"~{(len(todo) - n_ok) / max(rate, 1e-9) / 3600:.1f} h left)", flush=True)
        if jobs <= 1:
            consume(map(_seed_task, tasks))
        else:
            import multiprocessing as mp
            with mp.Pool(jobs) as pool:
                consume(pool.imap_unordered(_seed_task, tasks))
    return path


def summarise(path, delta=None, muL=None, muDV=None):
    """Estimates + zero-event bounds. Three bounds, from weakest to strongest assumption:
      upper95_assumption_free   3/N x W   (W = 1 for nominal sampling, W = sup of the weight for the tilted proposal):
                                holds wherever the failure set lies in the hazard space (95 %, rule of three)
      upper95_tail_conditional  3/N x (largest weight among the 1 % of runs closest to contact): valid only if the
                                failure set lies inside the region where the twin's margin is smallest - a modelling
                                assumption, reported for comparison, NOT a bound to quote alone
      p_nominal + ci95          the importance-sampling estimate (meaningful once events occur)"""
    good, _, _ = _read_clean(path)
    rows = good
    if not rows:
        return None
    w = np.array([float(r["w"]) for r in rows])
    col = np.array([int(r["collision"]) for r in rows])
    mc = np.array([float(r["min_clear"]) for r in rows])
    nominal = bool(np.all(w == 1.0))
    alt = (muL is not None or muDV is not None)
    if alt:
        if nominal:
            raise ValueError("re-weighting to another nominal needs the tilted-proposal file (not --nominal)")
        w = weight(np.array([float(r["L"]) for r in rows]), np.array([float(r["dV"]) for r in rows]), muL, muDV)
    if delta is None:
        cj = os.path.join(HERE, "results", "rare_event_twin_calibration.json")
        delta = json.load(open(cj))["delta_m"] if os.path.exists(cj) else 0.0
    N = len(rows)
    lf, fac, missing = _link_factors(rows)        # 1.0 everywhere for a complete file
    w = w * lf
    W = (1.0 if nominal else w_sup(muL, muDV)) * max(fac.values())
    out = dict(file=os.path.basename(path), sampling="nominal" if nominal else "tilted proposal", N=N, delta_m=delta,
               nominal_model=dict(muL=NOMINAL["muL"] if muL is None else muL,
                                  muDV=NOMINAL["muDV"] if muDV is None else muDV),
               w_mean=float(w.mean()), w_max_seen=float(w.max()), w_sup=W, min_clear_min=float(mc.min()),
               min_clear_p001=float(np.percentile(mc, 0.1)), links={k: int(sum(r["link"] == k for r in rows))
                                                                   for k in LINK_P},
               link_poststrat_factor={k: round(v, 6) for k, v in fac.items()})
    if missing:
        out["warning"] = f"no runs yet for link(s) {', '.join(missing)}: bounds do not cover them"
    for name, fail in (("collision", col.astype(bool)), (f"min_clear_below_{delta:g}m", mc < delta)):
        x = w * fail
        p = float(x.mean())
        se = float(x.std(ddof=1) / math.sqrt(N)) if N > 1 else float("nan")
        k = int(fail.sum())
        o = dict(events=k, p_nominal=p, ci95=[max(0.0, p - 1.96 * se), p + 1.96 * se])
        if k == 0:
            o["upper95_assumption_free"] = None if missing else 3.0 / N * W
            tail = mc <= np.percentile(mc, 1.0)
            o["upper95_tail_conditional"] = 3.0 / N * float(w[tail].max())
        out[name] = o
    out["runs_needed_for_1e-6_assumption_free"] = int(math.ceil(3.0 * W / 1e-6))
    out["near_miss_counts"] = {f"min_clear<{t:g}m": int((mc < t).sum())
                               for t in sorted({float(delta), 2.0 * delta, 5.0, 8.0})}
    idx = np.argsort(mc)[:10]
    out["closest"] = [dict({k: rows[i][k] for k in FIELDS if k not in ("min_ttc",)}, min_clear=float(mc[i]))
                      for i in idx]
    return out


def evt_tail(path, delta, q=0.05, n_boot=2000, seed=5):
    """Weighted peaks-over-threshold fit (GPD, method of moments) to the LOWER tail of the minimum clear gap
    under the nominal model; extrapolates P(min clear < delta) with a bootstrap 95 % interval. xi < 0 = bounded
    tail; if its endpoint lies above delta the fitted probability is 0."""
    rows, _, _ = _read_clean(path)
    m = np.array([float(r["min_clear"]) for r in rows])
    w = np.array([float(r["w"]) for r in rows]) * _link_factors(rows)[0]   # post-stratified (1.0 if complete)

    def fit(m_, w_):
        o = np.argsort(m_)
        cw = np.cumsum(w_[o]) / w_.sum()
        u = m_[o][np.searchsorted(cw, q)]
        sel = m_ < u
        if sel.sum() < 20:
            return None
        y = u - m_[sel]
        ww = w_[sel] / w_[sel].sum()
        mu = float((ww * y).sum())
        var = float((ww * (y - mu) ** 2).sum())
        if var <= 0:
            return None
        xi = 0.5 * (1.0 - mu * mu / var)
        sig = 0.5 * mu * (mu * mu / var + 1.0)
        pu = float(w_[sel].sum() / w_.sum())                     # nominal P(min clear < u)
        yd = u - delta
        if yd <= 0:
            return dict(u=float(u), xi=xi, sigma=sig, p=pu)
        if xi < 0 and yd >= sig / (-xi):
            p = 0.0
        else:
            p = pu * (1.0 + xi * yd / sig) ** (-1.0 / xi) if abs(xi) > 1e-9 else pu * math.exp(-yd / sig)
        return dict(u=float(u), xi=xi, sigma=sig, p=float(p),
                    endpoint=(float(u - sig / (-xi)) if xi < 0 else None))
    base = fit(m, w)
    if base is None:
        return None
    rng = np.random.default_rng(seed)
    ps, xis = [], []
    for _ in range(n_boot):
        i = rng.integers(0, len(m), len(m))
        f = fit(m[i], w[i])
        if f is not None:
            ps.append(f["p"])
            xis.append(f["xi"])
    base.update(p_ci95=[float(np.percentile(ps, 2.5)), float(np.percentile(ps, 97.5))],
                xi_ci95=[float(np.percentile(xis, 2.5)), float(np.percentile(xis, 97.5))], q=q, delta=delta)
    return base


def worst(arm, pol, pop=300, iters=10, elite=0.1, jobs=1, seed=7, out=None, spread=True):
    """Cross-entropy search for the hazard parameters that minimise the clear gap (falsification: it looks for the
    hardest cases, it bounds nothing). Continuous parameters get clipped-normal proposals inside the hazard model's
    supports, the link a categorical one; the closest runs are written to results/rare_event_twin_worst_*.json so
    chrono_rare_replay.py can re-run them in Chrono. spread=False searches the hazard only, with the identified
    plant (identical cars, as in Chrono) - separates what the hazard does from what the plant spread adds."""
    rng = np.random.default_rng(seed)
    box = {"L": NOMINAL["L"], "dV": NOMINAL["DV"], "off": OFF, "b0": B0}
    if spread:
        box.update(tau0=TAU, tau1=TAU, tau2=TAU, gbrk0=GBRK, gbrk1=GBRK, gbrk2=GBRK)
    mu = {k: 0.5 * (lo + hi) for k, (lo, hi) in box.items()}
    sd = {k: 0.5 * (hi - lo) for k, (lo, hi) in box.items()}
    names = list(LINK_P)
    pl = np.array([LINK_P[k] for k in names])
    hist, allr = [], []
    s0 = 90_000_000
    size = int(min(100, max(25, math.ceil(pop / max(1, 2 * jobs)))))
    import multiprocessing as mp
    pool = mp.Pool(jobs) if jobs > 1 else None
    try:
        for it in range(iters):
            rows = []
            for i in range(pop):
                r = {k: float(np.clip(rng.normal(mu[k], sd[k]), *box[k])) for k in box}
                r.update(seed=s0 + it * pop + i, link=names[rng.choice(len(names), p=pl)], w=1.0)
                if spread:
                    r["tau"] = np.array([r["tau0"], r["tau1"], r["tau2"]])
                    r["gbrk"] = np.array([r["gbrk0"], r["gbrk1"], r["gbrk2"]])
                rows.append(r)
            rows.sort(key=lambda r: r["link"])                    # one link per chunk where possible
            chunks = [(rows[j:j + size], arm, pol) for j in range(0, pop, size)]
            res = []
            for out_rows in (pool.imap(_batch, chunks) if pool else map(_batch, chunks)):
                res += out_rows
            byseed = {r["seed"]: r for r in rows}
            for o in res:
                o.update({k: byseed[o["seed"]][k] for k in box})   # unrounded values (replayable)
                o["spread"] = spread
                o["iter"] = it
            allr += res
            res.sort(key=lambda o: o["min_clear"])
            el = res[:max(2, int(elite * pop))]
            for k in box:
                v = np.array([o[k] for o in el], float)
                mu[k] = 0.7 * float(v.mean()) + 0.3 * mu[k]
                sd[k] = max(0.02 * (box[k][1] - box[k][0]), 0.7 * float(v.std()) + 0.3 * sd[k])
            cnt = np.array([sum(o["link"] == n for o in el) for n in names], float)
            pl = 0.7 * (cnt + 0.5) / (cnt + 0.5).sum() + 0.3 * pl
            hist.append(dict(iter=it, closest=res[0]["min_clear"],
                             elite_mean=float(np.mean([o["min_clear"] for o in el])),
                             collisions=int(sum(o["collision"] for o in res)), mu={k: mu[k] for k in box},
                             link_p={n: float(q) for n, q in zip(names, pl)}))
            gb = (f" gbrk {mu['gbrk0']:.2f}/{mu['gbrk1']:.2f}/{mu['gbrk2']:.2f}" if spread else " (identified plant)")
            print(f"   CE iter {it}: closest {res[0]['min_clear']:.2f} m, elite mean {hist[-1]['elite_mean']:.2f} m, "
                  f"collisions {hist[-1]['collisions']}, mu dV {mu['dV']:.1f} L {mu['L']:.1f} off {mu['off']:+.2f}"
                  + gb, flush=True)
    finally:
        if pool:
            pool.close()
            pool.join()
    allr.sort(key=lambda o: o["min_clear"])
    out = out or os.path.join(HERE, "results",
                              f"rare_event_twin_worst_{arm}_{pol}{'' if spread else '_identified'}.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(dict(arm=arm, policy=pol, spread=spread, runs=len(allr), pop=pop, iters=iters, history=hist,
                   closest=allr[:30]),
              open(out, "w"), indent=1, default=float)
    print(f"   {len(allr)} adversarial runs, {sum(o['collision'] for o in allr)} collisions, closest "
          f"{allr[0]['min_clear']:.2f} m -> {os.path.relpath(out, HERE)}")
    return allr[:30], hist


# ----------------------------------------------------------------------------------------------- verify
def verify():
    """(1) Synthetic failure rule with a known nominal probability: the IS estimate must recover it.
    (2) Per-seed sampling: a seed gives the same sample whatever the batch (exact resume).
    (3) Mean weight ~1 and no weight above the analytic supremum W_SUP."""
    rng = np.random.default_rng(3)
    N0 = 4_000_000
    L = _texp_sample(rng, NOMINAL["muL"], *NOMINAL["L"], N0)
    dV = _texp_sample(rng, NOMINAL["muDV"], *NOMINAL["DV"], N0)
    rule = lambda L_, d_: (L_ > 6.0) & (d_ > 11.0)                # deep in both tails
    p_true = float(rule(L, dV).mean())
    rows = draw(20000, 0, tilted=True)
    Lq = np.array([r["L"] for r in rows])
    dq = np.array([r["dV"] for r in rows])
    wq = np.array([r["w"] for r in rows])
    x = wq * rule(Lq, dq)
    p = x.mean()
    se = x.std(ddof=1) / math.sqrt(len(x))
    ok1 = abs(p - p_true) <= 3 * se + 1e-9 and p > 0
    print(f"verify 1: nominal P = {p_true:.3e} (plain MC, {N0:,} draws); IS = {p:.3e} +/- {1.96 * se:.1e} "
          f"from 20,000 draws -> {'PASS' if ok1 else 'FAIL'}")
    a = draw_seeds([7, 8, 9, 10], True)[2]
    b = draw_seeds([9], True)[0]
    ok2 = all((np.array_equal(a[k], b[k]) if isinstance(a[k], np.ndarray) else a[k] == b[k]) for k in a)
    print(f"verify 2: seed 9 drawn alone == seed 9 drawn in a batch -> {'PASS' if ok2 else 'FAIL'}")
    ok3 = abs(wq.mean() - 1.0) < 0.05 and wq.max() <= W_SUP + 1e-12
    print(f"verify 3: mean weight {wq.mean():.3f} (~1), max {wq.max():.3f} <= sup {W_SUP:.3f} -> "
          f"{'PASS' if ok3 else 'FAIL'}")
    links = [r["link"] for r in rows]
    ok4 = all(abs(links.count(k) / len(links) - LINK_P[k]) < 1e-9 for k in LINK_P)
    print(f"verify 4: link shares {', '.join(f'{k} {links.count(k) / len(links):.2f}' for k in LINK_P)} "
          f"-> {'PASS' if ok4 else 'FAIL'}")
    from collections import Counter
    cum, ok5 = Counter(), True
    tasks = _schedule(range(30000), 300)
    for i, c in enumerate(tasks):                 # after every round of 5 batches the shares are exactly LINK_P
        cum[LINK_OF[c[0] % 5]] += len(c)
        if (i + 1) % 5 == 0:
            tot = sum(cum.values())
            ok5 &= all(abs(cum[k] / tot - LINK_P[k]) < 1e-9 for k in LINK_P)
    ok5 &= sorted(s for c in tasks for s in c) == list(range(30000))
    _, fac_eq, _ = _link_factors([{"link": k} for k in LINK_P for _ in range(100)])     # a 25/25/25/25 file
    _, fac_ok, _ = _link_factors([{"link": LINK_OF[s % 5]} for s in range(1000)])         # a complete file
    ok5 &= (abs(fac_eq["severe"] - 1.6) < 1e-12 and all(abs(fac_eq[k] - 0.8) < 1e-12 for k in LINK_P if k != "severe")
            and all(v == 1.0 for v in fac_ok.values()))
    print(f"verify 5: partial runs stay stratified ({len(tasks)} batches), equal-share file re-weighted "
          f"{fac_eq['severe']:.2f}/{fac_eq['moderate']:.2f}, complete file factor 1 -> {'PASS' if ok5 else 'FAIL'}")
    return ok1 and ok2 and ok3 and ok4 and ok5


def main():
    ap = argparse.ArgumentParser(description="twin rare-event study (item 6)")
    ap.add_argument("cmd", choices=["verify", "calibrate", "estimate", "summary", "worst"])
    ap.add_argument("--arm", default="acc3", choices=list(ARM_OPTS))
    ap.add_argument("--policy", default="law", choices=["law", "ccp"])
    ap.add_argument("--n", type=int, default=20000)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--batch", type=int, default=300,
                    help="runs per task (one link per task); ~0.8 GB RAM per worker at 300 - lower it if RAM is short")
    ap.add_argument("--pop", type=int, default=300, help="worst: runs per cross-entropy iteration")
    ap.add_argument("--iters", type=int, default=10, help="worst: cross-entropy iterations")
    ap.add_argument("--no-spread", action="store_true",
                    help="worst: identified plant only (identical cars, as in Chrono); default searches the spread too")
    ap.add_argument("--nominal", action="store_true", help="sample the nominal model (plain MC) instead of the tilt")
    ap.add_argument("--delta", type=float, default=None)
    ap.add_argument("--muL", type=float, default=None, help="summary: re-weight to another nominal mean blackout (s)")
    ap.add_argument("--muDV", type=float, default=None, help="summary: re-weight to another nominal mean brake (m/s)")
    a = ap.parse_args()
    if a.cmd == "verify":
        return 0 if verify() else 1
    if a.cmd == "calibrate":
        calibrate()
        return 0
    if a.cmd == "worst":
        top, _ = worst(a.arm, a.policy, pop=a.pop, iters=a.iters, jobs=a.jobs, spread=not a.no_spread)
        for o in top[:5]:
            print({k: (round(o[k], 3) if isinstance(o[k], float) else o[k])
                   for k in ("seed", "L", "dV", "off", "b0", "link", "tau0", "tau1", "tau2", "gbrk0", "gbrk1", "gbrk2",
                             "min_clear", "collision") if k in o})
        return 0
    if a.cmd == "estimate":
        estimate(a.arm, a.policy, a.n, a.jobs, a.batch, tilted=not a.nominal)
    if not os.path.exists(out_path(a.arm, a.policy, not a.nominal)):
        print(f"no runs yet: {os.path.relpath(out_path(a.arm, a.policy, not a.nominal), HERE)} (run 'estimate' first)")
        return 1
    s = summarise(out_path(a.arm, a.policy, not a.nominal), a.delta, a.muL, a.muDV)
    alt = a.muL is not None or a.muDV is not None
    if s is not None and not alt:
        s["evt"] = evt_tail(out_path(a.arm, a.policy, not a.nominal), s["delta_m"])
    print(json.dumps(s, indent=1))
    js = out_path(a.arm, a.policy, not a.nominal).replace(
        ".csv", f"_summary{f'_muL{a.muL:g}_muDV{a.muDV:g}' if alt else ''}.json")
    json.dump(s, open(js, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
