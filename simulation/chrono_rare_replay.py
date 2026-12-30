# -*- coding: utf-8 -*-
"""
chrono_rare_replay.py  --  item 6: re-run the twin's closest rare-event cases in Chrono (needs PyChrono).

Closes the loop of rare_event_twin.py. The calibration (240 Chrono runs: 8 m/s brake, severe link) fixed the margin
delta by which the twin may be optimistic. The hazard study and the adversarial (cross-entropy) search then find the
hardest cases far outside that set - deep brakes, fast links, long blackouts. This script replays those cases in
Chrono with the same hazard (same seed -> same per-seed leader dips and spawn offsets; same blackout window, brake
onset and depth, link, fallback arm and policy) and checks that Chrono's minimum clear gap is not below the twin's by
more than delta.

The twin's per-car actuator-lag / brake-gain spread (domain randomisation) has no Chrono counterpart (the Chrono
platoon is three identical HMMWVs), so every case is also re-run in the twin WITHOUT the spread (identified plant):
the delta check compares like with like, and the spread value is reported beside it.

    python chrono_rare_replay.py --from results/rare_event_twin_worst_acc3_law.json --top 10 --jobs 4
    python chrono_rare_replay.py --from results/rare_event_twin_acc3_ccp.csv --top 10 --jobs 4
    python chrono_rare_replay.py --from results/rare_event_twin_acc3_law_nominal_summary.json --top 10 --jobs 4
      (the 10 closest runs of a 3e6-run nominal study, read from its summary - no need to load the 0.33 GB CSV)
Output: results/rare_event_replay_<source>.csv (an existing file is moved to *_prev_<time>.csv, never deleted).
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

MODE = {"none": "adaptive+dc", "acc": "adaptive+dc+acc", "acc2": "adaptive+dc+acc2", "acc3": "adaptive+dc+acc3"}
CONTROLLER = {"law": "cacc", "ccp": "ccp"}
CONTACT_CC = 4.6                    # centre-to-centre distance at contact (vehicle length), as in rare_event_twin.py
CASE_KEYS = ("seed", "L", "dV", "off", "b0", "link", "tau0", "tau1", "tau2", "gbrk0", "gbrk1", "gbrk2", "min_clear")


def load_cases(src, top):
    """Closest `top` cases of a worst-search JSON, a `summary` JSON or a hazard-study CSV, plus the arm and policy
    they belong to. A summary JSON lists its 10 closest runs but names only its run file, so the arm and policy are
    read from that file name (added 2026-11-30; worst-search JSONs and CSVs are read exactly as before)."""
    if src.endswith(".json"):
        d = json.load(open(src))
        arm, pol = d.get("arm"), d.get("policy")
        if arm is None or pol is None:
            m = re.search(r"rare_event_twin_([a-z0-9]+)_(law|ccp)(?:_nominal)?\.csv$", str(d.get("file", "")))
            if m:
                arm, pol = arm or m.group(1), pol or m.group(2)
        rows = d["closest"]
    else:
        import rare_event_twin as R
        rows, _, _ = R._read_clean(src)
        m = re.search(r"rare_event_twin_([a-z0-9]+)_(law|ccp)(?:_nominal)?\.csv$", os.path.basename(src))
        arm, pol = (m.group(1), m.group(2)) if m else (None, None)
    cases = []
    for r in rows:
        c = {k: r[k] for k in CASE_KEYS if k in r}
        for k in c:
            if k != "link" and c[k] not in ("", None):
                c[k] = int(c[k]) if k == "seed" else float(c[k])
        cases.append(c)
    cases.sort(key=lambda c: c["min_clear"])
    seen, out = set(), []
    for c in cases:                               # one entry per seed (a JSON may repeat a seed across iterations)
        if c["seed"] in seen:
            continue
        seen.add(c["seed"])
        out.append(c)
    return out[:top], arm, pol


def twin_identified(cases, arm, pol):
    """The same hazards in the twin with the identified plant (no lag / brake-gain spread)."""
    import rare_event_twin as R
    res = {}
    for lk in sorted({c["link"] for c in cases}):
        cs = [dict(seed=c["seed"], L=c["L"], dV=c["dV"], off=c["off"], b0=c["b0"]) for c in cases if c["link"] == lk]
        o = R.run(cs, arm, pol, R.LINKS[lk])
        for c, mc, col in zip(cs, o["min_clear"], o["collision"]):
            res[c["seed"]] = (float(mc), bool(col))
    return res


def job(task):
    import chrono_six_adaptive as C
    import rare_event_twin as R
    c, arm, pol = task
    delay, loss, rate = R.LINKS[c["link"]]
    t0 = time.time()
    r = C.run_scenario(MODE[arm], delay, loss, rate, int(c["seed"]), HERE, watch=False, write_csv=False,
                       blackout=(float(c["b0"]), float(c["L"])), brake_offset=float(c["off"]), smooth_act=True,
                       controller=CONTROLLER[pol], brake_depth=float(c["dV"]))
    mc = min(r["min_gap12_w"], r["min_gap23_w"]) - CONTACT_CC
    print(f"  done seed {c['seed']}  L {c['L']:.2f} s  dV {c['dV']:.1f} m/s  {c['link']:10s}  Chrono min clear "
          f"{mc:6.2f} m  {'COLLISION' if r['collision'] else 'safe'}  ({time.time() - t0:.0f} s)", flush=True)
    return dict(seed=c["seed"], chrono_min_clear=float(mc), chrono_collision=bool(r["collision"]),
                chrono_min_ttc=float(r.get("min_ttc_w", float("nan"))), chrono_frac_fb=float(r.get("frac_fb", 0.0)))


def main():
    ap = argparse.ArgumentParser(description="replay the twin's closest rare-event cases in Chrono (item 6)")
    ap.add_argument("--from", dest="src", required=True,
                    help="worst-search JSON, summary JSON or hazard-study CSV (results/...)")
    ap.add_argument("--top", type=int, default=10)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--arm", default=None, choices=list(MODE), help="override (normally read from the source)")
    ap.add_argument("--policy", default=None, choices=list(CONTROLLER))
    ap.add_argument("--delta", type=float, default=None, help="margin (default: results/rare_event_twin_calibration.json)")
    a = ap.parse_args()
    src = a.src if os.path.isabs(a.src) else os.path.join(HERE, a.src)
    cases, arm, pol = load_cases(src, a.top)
    arm, pol = a.arm or arm, a.policy or pol
    if not cases or arm not in MODE or pol not in CONTROLLER:
        print(f"nothing to replay (cases {len(cases)}, arm {arm}, policy {pol}) - pass --arm/--policy if needed")
        return 1
    delta = a.delta
    if delta is None:
        cj = os.path.join(HERE, "results", "rare_event_twin_calibration.json")
        delta = json.load(open(cj))["delta_m"] if os.path.exists(cj) else 1.5
    print(f"replaying {len(cases)} cases of {os.path.basename(src)} in Chrono: arm {arm} ({MODE[arm]}), policy {pol} "
          f"(controller {CONTROLLER[pol]}), margin delta {delta:g} m")
    tid = twin_identified(cases, arm, pol)
    tasks = [(c, arm, pol) for c in cases]
    if a.jobs <= 1:
        res = [job(t) for t in tasks]
    else:
        from multiprocessing import Pool
        with Pool(a.jobs) as pool:
            res = list(pool.imap_unordered(job, tasks))
    by = {r["seed"]: r for r in res}
    rows = []
    for c in cases:
        r = by[c["seed"]]
        ti, tcol = tid[c["seed"]]
        rows.append(dict(source=os.path.basename(src), arm=arm, policy=pol, **{k: c.get(k, "") for k in CASE_KEYS
                                                                               if k != "min_clear"},
                         twin_spread_min_clear=c["min_clear"], twin_identified_min_clear=round(ti, 3),
                         twin_identified_collision=tcol, chrono_min_clear=round(r["chrono_min_clear"], 3),
                         chrono_collision=r["chrono_collision"], chrono_min_ttc=r["chrono_min_ttc"],
                         chrono_frac_fb=r["chrono_frac_fb"],
                         twin_minus_chrono=round(ti - r["chrono_min_clear"], 3)))
    stem = os.path.splitext(os.path.basename(src))[0].replace("rare_event_twin_", "")
    out = os.path.join(HERE, "results", f"rare_event_replay_{stem}.csv")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    if os.path.exists(out):
        prev = out.replace(".csv", time.strftime("_prev_%Y%m%d_%H%M%S.csv"))
        os.replace(out, prev)
        print(f"  (previous result moved to {os.path.basename(prev)})")
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"\n{'seed':>9s} {'L s':>5s} {'dV':>5s} {'off':>5s} {'link':10s} | {'twin spread':>11s} {'twin ident':>10s} "
          f"{'Chrono':>7s} | {'twin-Chrono':>11s}")
    for r in rows:
        print(f"{r['seed']:9d} {float(r['L']):5.2f} {float(r['dV']):5.1f} {float(r['off']):+5.2f} {r['link']:10s} | "
              f"{r['twin_spread_min_clear']:11.2f} {r['twin_identified_min_clear']:10.2f} {r['chrono_min_clear']:7.2f} | "
              f"{r['twin_minus_chrono']:+11.2f}{'  CHRONO COLLISION' if r['chrono_collision'] else ''}")
    d = [r["twin_minus_chrono"] for r in rows]
    ok = sum(x <= delta for x in d)
    nc = sum(r["chrono_collision"] for r in rows)
    print(f"\ntwin (identified plant) optimism over Chrono: max {max(d):+.2f} m, mean {sum(d) / len(d):+.2f} m; "
          f"within delta = {delta:g} m in {ok}/{len(d)} cases; Chrono collisions {nc}/{len(d)}; "
          f"closest Chrono clear gap {min(r['chrono_min_clear'] for r in rows):.2f} m")
    print("  -> " + ("the margin delta held on every replayed case" if ok == len(d) else
                     "the margin delta did NOT hold on every case: widen delta (calibrate on these cases) before "
                     "using twin results as evidence") + f"   [{os.path.relpath(out, HERE)}]")
    return 0


if __name__ == "__main__":
    sys.exit(main())
