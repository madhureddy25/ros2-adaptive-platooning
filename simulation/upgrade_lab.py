# -*- coding: utf-8 -*-
"""
upgrade_lab.py  --  candidate upgrades of the adaptive controller stack, measured in the twin (ccp_twin.py)
BEFORE anything is changed in the Chrono harness.

Stack arms (each run with the CHRONO-6 law and with the learned CCP policy as the gap policy):
  A0  adaptive + dc, no fallback                      (CHRONO-6/7 'adaptive+dc')
  A1  + ACC fallback as it is                         ('+acc': dark > 0.5 s -> ACC, back after < 0.25 s for 0.5 s, gap 0.9 s)
  A2  + fallback fixes                                (hand back after < 0.40 s for 0.5 s; ACC gap 1.0 s)
  A3  + V2V-vs-range-sensor cross-check              (switch to ACC when the V2V picture disagrees with the sensor)
  A4  + always-on collision guard                     (the Phase-2 guard on the range sensor)
  A5  + confirm-before-switch                         (stay on CACC through short outages while V2V and sensor agree;
                                                        ACC when they disagree or the age > 1 s)
  A5 is what Chrono runs as the '+acc2' modes (fallback2.FallbackV2; test_fallback2.py shows the two are identical)
  A6  + R1 fresh agreement clock + R2 sensor-corrected CACC   (= '+acc3', fallback2.FallbackV3; test_fallback3.py)
Scenarios (20 seeds each):
  S1  blackout 2/3/5 s on the severe link (10 Hz, 0.1 s, 5 %) with an 8 m/s leader brake 0.5 s into it
  S1e the same, brake starting 0.5 s BEFORE the blackout
  S2  high-delay link (10 Hz, 0.2 s, 5 %) with a 2 s blackout and a 3 m/s brake: does the platoon come back to CACC?
  S3  wrong-but-fresh data: the leader's broadcast position jumps +6 m at 25 s (GPS fault / spoof), 8 m/s brake at 30 s
  S4  normal links (the five CHRONO-7 links, jitter 0.15 s, 30 % bursty loss): false activations must stay at 0

    python upgrade_lab.py          -> results/upgrade_lab.csv, results/upgrade_lab.json   (~2 min)
"""
from __future__ import annotations

import csv
import json
import os
import time

import numpy as np

import ccp_twin as T

HERE = os.path.dirname(os.path.abspath(__file__))
SEEDS = range(601, 621)
ARMS = [
    ("A0 adaptive+dc", dict(fallback=False), {}),
    ("A1 +ACC fallback (now)", dict(fallback=True), {}),
    ("A2 +fallback fixes", dict(fallback=True), dict(fb_release="fresh", acc_h0=1.0)),
    ("A3 +cross-check", dict(fallback=True), dict(fb_release="fresh", acc_h0=1.0, xcheck=True)),
    ("A4 +collision guard", dict(fallback=True), dict(fb_release="fresh", acc_h0=1.0, xcheck=True, guard=True)),
    ("A5 confirm-before-switch", dict(fallback=True), dict(fb_release="fresh", acc_h0=1.0, xcheck=True, guard=True,
                                                          fb_trigger="confirm")),
    ("A6 +R1 +R2 (acc3)", dict(fallback=True), dict(fb_release="fresh", acc_h0=1.0, xcheck=True, guard=True,
                                                    fb_trigger="confirm", xc_fresh=True, pos_corr=True)),
]
SEVERE = [(0.0, 10.0, 0.10, 0.05, 1.0, 0.0)]


def scenarios():
    out = []
    for bd in (2.0, 3.0, 5.0):
        out.append(("S1 blackout + brake", f"{bd:.0f} s blackout, brake 0.5 s after", "stress",
                    dict(blackout=(20.0, bd), brake_offset=0.5, brake_depth=8.0, segs=SEVERE), None))
    out.append(("S1e brake then blackout", "3 s blackout, brake 0.5 s before", "stress",
                dict(blackout=(20.0, 3.0), brake_offset=-0.5, brake_depth=8.0, segs=SEVERE), None))
    out.append(("S2 high-delay blackout", "10 Hz 0.2 s, 2 s blackout, 3 m/s brake", "stress",
                dict(blackout=(20.0, 2.0), brake_offset=0.5, brake_depth=3.0,
                     segs=[(0.0, 10.0, 0.20, 0.05, 1.0, 0.0)]), None))
    out.append(("S3 GPS jump +6 m", "leader position +6 m from 25 s, 8 m/s brake at 30 s", "stress",
                dict(blackout=(30.0, 0.0), brake_offset=0.0, brake_depth=8.0,
                     segs=[(0.0, 20.0, 0.10, 0.05, 1.0, 0.0)]), ("xbias", 0, 25.0, 6.0)))
    for name, d, l, r in (("baseline", 0.10, 0.05, 500.0), ("moderate", 0.10, 0.05, 50.0),
                          ("degraded", 0.10, 0.05, 20.0), ("severe", 0.10, 0.05, 10.0),
                          ("high-delay", 0.20, 0.05, 10.0)):
        out.append(("S4 normal", f"{name} ({r:.0f} Hz, {d:.1f} s)", "chrono", (d, l, r), None))
    out.append(("S4 normal", "jitter 0.15 s (20 Hz)", "link", dict(segs=[(0.0, 20.0, 0.10, 0.05, 1.0, 0.15)]), None))
    out.append(("S4 normal", "30 % bursty loss (10 Hz)", "link", dict(segs=[(0.0, 10.0, 0.10, 0.30, 4.0, 0.0)]), None))
    return out


def run(only=None, cond_filter=None, arms=None):
    ccp = T.CCP(np.array(json.load(open(os.path.join(HERE, "ccp_policy.json")))["theta"]))
    pols = [T.Chrono6Law(), ccp]
    rows = []
    t0 = time.time()
    for fam, label, prof, cond, fault in scenarios():
        if only and not fam.startswith(only):
            continue
        if cond_filter and cond_filter not in label:
            continue
        E = T.make_episodes(SEEDS, prof, cond=cond, fallback=True)          # once per scenario
        if fault is not None:
            _, sender, t_on, bias = fault
            E.xbias = np.zeros((E.B, 2, E.K))
            E.xbias[:, sender, int(t_on / T.DT):] = bias
        for arm, mk, sk in ARMS:
            if arms and arm.split()[0] not in arms:
                continue
            E.fallback = mk["fallback"]
            E.fb_ep[:] = mk["fallback"]
            res = T.simulate(T.tile(E, len(pols)), T.MultiPolicy(pols, E.B), **sk)
            for j, p in enumerate(pols):
                m = T.split(res, E.B, j)
                ttc = m["min_ttc"][np.isfinite(m["min_ttc"]) & ~m["collision"]]
                rows.append(dict(scenario=fam, condition=label, arm=arm, policy=p.name, seeds=E.B,
                                 collisions=int(m["collision"].sum()),
                                 min_gap=round(float(np.min(m["min_gap"])), 2),
                                 min_gap_p5=round(float(np.percentile(m["min_gap"], 5)), 2),
                                 ttc_p5=round(float(np.percentile(ttc, 5)), 2) if len(ttc) else float("nan"),
                                 acc_time=round(float(m["fb_frac"].mean()), 3),
                                 guard_time=round(float(m["guard_frac"].mean()), 4),
                                 xcheck_trig=round(float(m["xcheck_triggers"].mean()), 2),
                                 corr_time=round(float(m["corr_frac"].mean()), 3),
                                 rms_jerk=round(float(m["rms_jerk"].mean()), 3),
                                 rms_own=round(float(m["rms_own"].mean()), 3),
                                 h_mean=round(float(m["h_mean"].mean()), 3)))
        print(f"  {fam:24s} {label:52s} done ({time.time() - t0:.0f} s)", flush=True)
    return rows


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default=None, help="scenario prefix, e.g. S1 / S2 / S3 / S4")
    ap.add_argument("--cond", default=None, help="only conditions whose label contains this text")
    ap.add_argument("--arms", default=None, help="comma list, e.g. A1,A5")
    a = ap.parse_args()
    rows = run(a.only, a.cond, a.arms.split(",") if a.arms else None)
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    tag = ((f"_{a.only.replace(' ', '')}" if a.only else "") + (f"_{a.cond.split()[0]}" if a.cond else "")
           + (f"_{a.arms.replace(',', '')}" if a.arms else ""))
    with open(os.path.join(HERE, "results", f"upgrade_lab{tag}.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    json.dump(rows, open(os.path.join(HERE, "results", f"upgrade_lab{tag}.json"), "w"), indent=1)
    cur = None
    for r in rows:
        key = (r["scenario"], r["condition"])
        if key != cur:
            print(f"\n{r['scenario']} | {r['condition']}")
            cur = key
        print(f"   {r['arm']:24s} {r['policy']:14s} coll {r['collisions']:2d}  minGap {r['min_gap']:6.2f} p5 {r['min_gap_p5']:6.2f}"
              f"  TTCp5 {r['ttc_p5']:6.2f}  ACC {r['acc_time']:.3f}  guard {r['guard_time']:.4f}  xc {r['xcheck_trig']:.2f}"
              f"  rms {r['rms_own']:.2f}  h {r['h_mean']:.2f}")
    print(f"\n-> results/upgrade_lab{tag}.csv")


if __name__ == "__main__":
    main()
