#!/usr/bin/env python3
"""
run_suite.py  --  run ONE control strategy through EVERY scenario (the guide's experiment order).

Instead of running all 6 controllers on one scenario, this takes a single strategy and launches
the whole scenario suite with it, one scenario at a time, then prints a PASS/FAIL summary and saves
each scenario's full console output to suite_logs/.

    python run_suite.py --strategy dmpc            # dmpc through all scenarios
    python run_suite.py --strategy baseline        # sanity: should match originals
    python run_suite.py --strategy marl            # uses marl_policy.json if present
    python run_suite.py --strategy all             # every strategy x every scenario (long!)
    python run_suite.py --strategy dmpc --only chrono9b_election.py,chrono_c_flapping.py
    python run_suite.py --strategy dmpc --timeout 900

Runs headless (no --watch). Each scenario is a full PyChrono run, so a full suite takes a while.
"""
import sys, os, subprocess, argparse, time, re

HERE = os.path.dirname(os.path.abspath(__file__))

# the canonical 8 scenarios (12A/12B use the TRAFFIC variants, per the experiment matrix)
SCENARIOS = [
    "chrono9b_election.py",        # 9B  leader election
    "chrono_nine_d_rejoin.py",     # 9D  rejoin
    "chrono_eleven_combined.py",   # 11  combined
    "chrono_a_degradation.py",     # A   communication degradation
    "chrono_b_cascade.py",         # B   cascade
    "chrono_c_flapping.py",        # C   flapping
    "chrono_twelve_a_traffic.py",  # 12A rear join + traffic
    "chrono_twelve_b_traffic.py",  # 12B middle join + traffic
    "chrono_emv_preempt.py",       # EMV emergency-vehicle priority (ambulance preemption)
]
# (the non-traffic join files chrono_twelve_a_join.py / chrono_twelve_b_joinmid.py are still
#  runnable individually via  --only chrono_twelve_a_join.py  if you want the traffic-free join)

STRATEGIES = ["baseline", "dmpc", "consensus", "event", "ftc", "marl"]
EXTRA_STRATEGIES = ["sscacc", "ccp"]   # string-stable CACC (ss_cacc.py), continuous comms-state policy (item 4)


def scan(out):
    """Pull a short status hint out of a scenario's stdout."""
    hints = []
    if re.search(r"VERDICT:\s*PASS", out): hints.append("VERDICT:PASS")
    if re.search(r"VERDICT:\s*FAIL", out): hints.append("VERDICT:FAIL")
    if re.search(r"\bCOLLISION\b", out):    hints.append("COLLISION")
    if re.search(r"no collision:\s*OK", out): hints.append("no-collision:OK")
    if re.search(r"\[FAIL\]", out):          hints.append("[FAIL]")
    return ", ".join(hints) if hints else "(ran)"


def run_one(strategy, script, logdir, timeout):
    cmd = [sys.executable, os.path.join(HERE, script), "--strategy", strategy]
    t0 = time.time()
    try:
        p = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True, timeout=timeout)
        out = (p.stdout or "") + "\n" + (p.stderr or "")
        rc = p.returncode
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or "") + "\n[TIMEOUT]"; rc = -9
    except Exception as e:
        out = f"[LAUNCH-ERROR] {e}"; rc = -1
    dt = time.time() - t0
    safe = re.sub(r"[^A-Za-z0-9_.-]", "_", strategy)   # never let a stray char break the log path
    with open(os.path.join(logdir, f"{safe}__{script.replace('.py','')}.txt"), "w", encoding="utf-8") as fh:
        fh.write(out)
    # Trust the scenario's OWN verdict first: heavy scenarios can print PASS then get killed on
    # teardown (e.g. LangSmith trace flush) -> rc!=0 but the run genuinely succeeded.
    vpass = bool(re.search(r"VERDICT:\s*PASS", out))
    vfail = bool(re.search(r"VERDICT:\s*FAIL", out))
    collision_bad = bool(re.search(r"\bCOLLISION\b", out)) and not re.search(r"no collision:\s*OK", out)
    if vpass or vfail:
        ok = vpass and not collision_bad
    else:
        ok = (rc == 0) and ("[FAIL]" not in out) and not collision_bad
    return ok, rc, dt, scan(out)


def run_strategy(strategy, scenarios, logdir, timeout):
    print("=" * 92)
    print(f"  SUITE: strategy = {strategy}   scenarios = {len(scenarios)}")
    print("=" * 92)
    rows = []
    for sc in scenarios:
        print(f"   running {sc:32s} ...", end="", flush=True)
        ok, rc, dt, hint = run_one(strategy, sc, logdir, timeout)
        print(f" {'OK ' if ok else 'XX '} rc={rc:<3} {dt:6.1f}s  [{hint}]")
        rows.append((sc, ok, rc, dt, hint))
    npass = sum(1 for _, ok, *_ in rows if ok)
    print("  " + "-" * 88)
    print(f"  {strategy}: {npass}/{len(rows)} scenarios ran clean")
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--strategy", default="baseline",
                    help="one of "+", ".join(STRATEGIES+EXTRA_STRATEGIES)+", 'all' (original 6) or 'all+sscacc'")
    ap.add_argument("--only", default="", help="comma list of scenario files to restrict to")
    ap.add_argument("--timeout", type=int, default=3000, help="seconds per scenario (traffic scenarios are slow)")
    args = ap.parse_args()

    scenarios = [s.strip() for s in args.only.split(",") if s.strip()] or SCENARIOS
    scenarios = [s for s in scenarios if os.path.exists(os.path.join(HERE, s))]
    logdir = os.path.join(HERE, "suite_logs"); os.makedirs(logdir, exist_ok=True)

    strat = args.strategy.strip().strip("\\/").lower()     # tolerate stray slash/whitespace (e.g. 'marl\')
    known = STRATEGIES + EXTRA_STRATEGIES
    if strat not in ("all", "all+sscacc") and strat not in known:
        print(f"[run_suite] unknown strategy '{args.strategy}'. Choose: {', '.join(known)}, 'all' (the original 6) "
              f"or 'all+sscacc'.")
        return 2
    strategies = STRATEGIES if strat == "all" else (STRATEGIES + ["sscacc"] if strat == "all+sscacc" else [strat])
    summary = {}
    t0 = time.time()
    for s in strategies:
        summary[s] = run_strategy(s, scenarios, logdir, args.timeout)

    # master summary
    print("\n" + "=" * 92)
    print("  MASTER SUMMARY  (rows = scenario, cols = strategy; OK = ran clean)")
    print("=" * 92)
    header = "  %-30s" % "scenario" + "".join(f"{s[:9]:>10s}" for s in strategies)
    print(header); print("  " + "-" * (30 + 10 * len(strategies)))
    for sc in scenarios:
        line = "  %-30s" % sc.replace(".py", "")
        for s in strategies:
            ok = dict((r[0], r[1]) for r in summary[s]).get(sc, False)
            line += f"{'OK':>10s}" if ok else f"{'XX':>10s}"
        print(line)
    print("  " + "-" * (30 + 10 * len(strategies)))
    print(f"  logs saved in: suite_logs/    total wall time {time.time()-t0:.0f}s")
    print("=" * 92)
    return 0


if __name__ == "__main__":
    sys.exit(main())