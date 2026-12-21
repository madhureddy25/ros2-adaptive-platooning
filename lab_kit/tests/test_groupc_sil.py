#!/usr/bin/env python3
"""
test_groupc_sil.py - software-in-the-loop checks of the Group C leader election (scenarios 1 / 5 / 6) with the real
RoverNode code (safety layer, V2V over UDP on localhost, logging) and simulated rover physics. About 4 min.

Scenarios (plan ELECT of laptop/campaigns.py, seed 1):
  1  drop    : R1 silent from 6 s  -> R2 PROMOTE once (< 0.6 s after the silence, i.e. before the data-age stop),
               R3 RETARGET/ADOPT to R2, everyone DONE, true gap > 0.35 m
  2  cascade : R1 silent from 5 s, R2 from 10 s -> R2 then R3 promoted (epochs 1 and 2), everyone DONE
  3  flap    : six 0.15 s silences then silent from 9 s -> exactly ONE election, after 9 s
Safety keeps final authority during role changes:
  4  E-stop at 6.3 s (inside the election window) -> every rover STOP OPERATOR_ESTOP
  5  R2 LiDAR frozen from 4 s -> R2 STOP LIDAR_MISSING_OR_STALE before R1 goes silent, no promotion
  6  election OFF, R1 silent from 6 s -> R2 STOP V2V_TIMEOUT (unchanged fail-safe)
  7  silent leader brakes hard after the promotion (R1 brake -0.6 m/s^2 at 8 s) -> no contact, gap > 0.35 m
R3 re-targeting (added 2026-12-21; in check 1 R2's epoch-1 packet usually reaches R3 before R3 notices the loss
itself, so R3 only ADOPTs and its RETARGET path is not exercised):
  8  R2 hears R1 0.12 s late (receive-side delay on R2 only), so R3 notices R1's loss first -> R3 RETARGET to R2,
     then ADOPT epoch 1; R2 promoted once (info age then 0.47-0.57 s, below its 0.6 s data-age stop); all DONE
    python tests/test_groupc_sil.py
"""
from __future__ import annotations

import os
import sys
import tempfile

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)
sys.path.insert(0, os.path.join(KIT, "sil"))
sys.path.insert(0, os.path.join(KIT, "laptop"))

import campaigns as CP  # noqa: E402
import sil_platoon as S  # noqa: E402

LOG = tempfile.mkdtemp(prefix="groupc_sil_")
RES = []
FLOOR = 0.35


def check(name, ok, detail=""):
    RES.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


def plan_run(cond):
    r = next(x for x in CP.plan("ELECT", seeds=[1]) if x.cond == cond)
    return r, {n: r.argv(n, log_dir=LOG, sil=True) for n in r.rovers}


def events(res, rover, prefix="ELECTION_"):
    s = res["summaries"].get(rover) or {}
    return [e for e in s.get("events", []) if str(e.get("event", "")).startswith(prefix)]


def outcomes(res):
    return {n: ((s or {}).get("outcome"), str((s or {}).get("reason", ""))[:34]) for n, s in res["summaries"].items()}


def all_done_safe(res):
    o = outcomes(res)
    return (all(v[0] == "DONE" for v in o.values()) and not res["contact"]
            and min(res["true_min_gap"].values()) > FLOOR), o


def main() -> int:
    # 1 drop
    r, argv = plan_run("drop")
    res = S.run(argv, timeout=60)
    ok, o = all_done_safe(res)
    p2, e3 = events(res, "R2"), events(res, "R3")
    prom = [e for e in p2 if e["event"] == "ELECTION_PROMOTE"]
    t_prom = prom[0]["event_t_run"] if prom else None
    ok &= len(prom) == 1 and t_prom is not None and 6.0 < t_prom < 6.6
    ok &= any(e["event"] in ("ELECTION_RETARGET", "ELECTION_ADOPT") and e["new_leader"] == "R2" for e in e3)
    ok &= not any(e["event"] == "ELECTION_PROMOTE" for e in e3)
    check("1  drop: R2 promoted once before the 0.6 s data-age stop, R3 follows R2, all DONE, gap > 0.35 m", ok,
          f"(R2 promote at {t_prom} s, R3 {[e['event'][9:] for e in e3]}, {o}, true min gap {res['true_min_gap']})")

    # 2 cascade
    r, argv = plan_run("cascade")
    res = S.run(argv, timeout=60)
    ok, o = all_done_safe(res)
    p2 = [e for e in events(res, "R2") if e["event"] == "ELECTION_PROMOTE"]
    p3 = [e for e in events(res, "R3") if e["event"] == "ELECTION_PROMOTE"]
    ok &= len(p2) == 1 and len(p3) == 1 and 5.0 < p2[0]["event_t_run"] < 5.6 and 10.0 < p3[0]["event_t_run"] < 10.6
    ok &= p2[0]["epoch"] == 1 and p3[0]["epoch"] == 2
    check("2  cascade: R2 promoted (epoch 1), then R3 (epoch 2), all DONE, gap > 0.35 m", ok,
          f"(R2 {[(e['event_t_run'], e['epoch']) for e in p2]}, R3 {[(e['event_t_run'], e['epoch']) for e in p3]}, "
          f"{o}, true min gap {res['true_min_gap']})")

    # 3 flap
    r, argv = plan_run("flap")
    res = S.run(argv, timeout=60)
    ok, o = all_done_safe(res)
    allp = [e for n in ("R2", "R3") for e in events(res, n) if e["event"] == "ELECTION_PROMOTE"]
    ok &= len(allp) == 1 and allp[0]["event_t_run"] > 9.0
    check("3  flap: six short silences -> 0 elections, real loss -> exactly 1 (after 9 s)", ok,
          f"(promotions {[(e['event_t_run']) for e in allp]}, {o})")

    # 4 E-stop inside the election window
    r, argv = plan_run("drop")
    res = S.run(argv, timeout=60, estop_at=6.3)
    o = outcomes(res)
    ok = all(v[0] == "STOP" and "OPERATOR_ESTOP" in v[1] for v in o.values()) and not res["contact"]
    check("4  E-stop at 6.3 s during the role change: every rover STOP OPERATOR_ESTOP", ok, f"({o})")

    # 5 LiDAR fault before the dropout: the safety layer stops R2, no promotion
    r, argv = plan_run("drop")
    argv["R2"] = argv["R2"] + ["--sw-fault", "lidar_freeze@4"]
    res = S.run(argv, timeout=60)
    o = outcomes(res)
    p2 = [e for e in events(res, "R2") if e["event"] == "ELECTION_PROMOTE"]
    ok = o["R2"][0] == "STOP" and "LIDAR_MISSING_OR_STALE" in o["R2"][1] and not p2 and not res["contact"]
    check("5  R2 LiDAR frozen at 4 s: R2 STOP LIDAR_MISSING_OR_STALE, no promotion", ok, f"({o})")

    # 6 election off: the unchanged V2V data-age stop
    r, argv = plan_run("drop")
    argv = {n: [x for x in a] for n, a in argv.items()}
    for n in argv:
        i = argv[n].index("--election")
        argv[n][i + 1] = "off"
    res = S.run(argv, timeout=60)
    o = outcomes(res)
    ok = o["R2"][0] == "STOP" and "V2V_TIMEOUT" in o["R2"][1] and not res["contact"]
    check("6  election off, R1 silent: R2 STOP V2V_TIMEOUT (fail-safe unchanged)", ok, f"({o})")

    # 7 the silent old leader brakes hard after the promotion
    r, argv = plan_run("drop")
    argv = {n: list(a) for n, a in argv.items()}
    argv["R1"] = [("brake" if x == "cruise" else x) for x in argv["R1"]] + ["--brake-at", "8", "--brake-decel",
                                                                             "-0.60"]
    res = S.run(argv, timeout=60)
    o = outcomes(res)
    p2 = [e for e in events(res, "R2") if e["event"] == "ELECTION_PROMOTE"]
    ok = len(p2) == 1 and not res["contact"] and min(res["true_min_gap"].values()) > FLOOR
    check("7  silent R1 brakes at 8 s (-0.6 m/s^2) after R2's promotion: no contact, gap > 0.35 m", ok,
          f"({o}, true min gap {res['true_min_gap']})")

    # 8 R3 re-targets before the new leader's packet arrives
    r, argv = plan_run("drop")
    argv = {n: list(a) for n, a in argv.items()}
    argv["R2"] = argv["R2"] + ["--inject-delay", "0.12"]
    res = S.run(argv, timeout=60)
    ok, o = all_done_safe(res)
    p2 = [e for e in events(res, "R2") if e["event"] == "ELECTION_PROMOTE"]
    seq3 = [(e["event"][9:], e["new_leader"], e.get("epoch")) for e in events(res, "R3")]
    t_p2 = p2[0]["event_t_run"] if p2 else None
    ok &= len(p2) == 1 and t_p2 is not None and 6.0 < t_p2 < 6.7
    ok &= [s[0] for s in seq3] == ["RETARGET", "ADOPT"] and all(s[1] == "R2" for s in seq3) and seq3[-1][2] == 1
    check("8  R3 notices the loss first: RETARGET to R2, then ADOPT epoch 1; R2 promoted once; all DONE", ok,
          f"(R2 promote at {t_p2} s, R3 {seq3}, {o}, true min gap {res['true_min_gap']})")

    n_fail = RES.count(False)
    print(f"\n{len(RES)} checks, {n_fail} FAIL; logs in {LOG}")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
