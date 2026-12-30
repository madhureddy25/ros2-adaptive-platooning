#!/usr/bin/env python3
"""
parse_suite.py  --  read suite_logs/ and build the results matrix + QUANTITATIVE metrics table.

After running the controller sweep (run_suite.py for each strategy), this scans every
suite_logs/<strategy>__<scenario>.txt, pulls the VERDICT and the scenario-specific metrics, and writes:
  * suite_pass_matrix.csv   -- rows=scenario, cols=strategy, PASS/FAIL
  * suite_metrics_long.csv  -- one row per (strategy,scenario) with all extracted metrics
and prints (a) the PASS/FAIL grid, (b) a quantitative metrics table for one strategy
(default baseline), and (c) a short reason for each FAIL.

Run from the project root (where suite_logs/ is):
    python parse_suite.py                 # metrics table for baseline
    python parse_suite.py --strategy dmpc # metrics table for a different controller
"""
import os, re, csv, argparse

HERE = os.path.dirname(os.path.abspath(__file__))
LOGDIR = os.path.join(HERE, "suite_logs")

STRATS = ["baseline", "dmpc", "consensus", "event", "ftc", "marl"]
SCEN_ORDER = ["chrono9b_election", "chrono_nine_d_rejoin", "chrono_eleven_combined",
              "chrono_a_degradation", "chrono_b_cascade", "chrono_c_flapping",
              "chrono_twelve_a_traffic", "chrono_twelve_b_traffic"]
SCEN_SHORT = {"chrono9b_election":"9B election", "chrono_nine_d_rejoin":"9D rejoin",
              "chrono_eleven_combined":"11 combined", "chrono_a_degradation":"A degradation",
              "chrono_b_cascade":"B cascade", "chrono_c_flapping":"C flapping",
              "chrono_twelve_a_traffic":"12A join+traf", "chrono_twelve_b_traffic":"12B join+traf"}

# metric name -> regex (first capture = value). All optional.
PATTERNS = {
    "detect_lat_s":  r"detect(?:ion)?\s*latency[^\d]*([\d.]+)\s*s",
    "promote_lat_s": r"promot[a-z]*[^\n]*?latency[^\d]*([\d.]+)\s*s",
    "rejoin_lat_s":  r"rejoin[^\n]*?latency[^\d]*([\d.]+)\s*s",
    "handshake_ms":  r"handshake[^\n]*?([\d.]+)\s*ms",
    "maneuver_s":    r"(?:total (?:join )?maneuver|maneuver)[^\d]*([\d.]+)\s*s",
    "min_gap_m":     r"min[^\n]*?gap[^\n]*?(\d+\.\d+)\s*m",
    "rms_gap_err_m": r"RMS gap[^\n:=]*[:=]\s*([-\d.]+)",
}

def read(fp):
    try:
        with open(fp, encoding="utf-8", errors="replace") as fh:
            return fh.read()
    except Exception:
        return ""

def verdict_of(txt):
    m = re.search(r"VERDICT:\s*(PASS|FAIL)", txt)
    if m: return m.group(1)
    return "PASS" if (re.search(r"\bPASS\b", txt) and not re.search(r"\bFAIL\b", txt)) else ("?" if txt else "-")

def collided(txt):
    return bool(re.search(r"\bCOLLISION\b", txt)) and not re.search(r"no collision:\s*OK", txt)

def fallback_of(txt):
    if re.search(r"SWITCH_CACC_TO_ACC", txt) or re.search(r"switched-to-ACC", txt) or re.search(r"acc=\[\s*[123]", txt):
        return "CACC->ACC"
    return "-"

def fail_reason(txt):
    hits = []
    for line in txt.splitlines():
        if ": FAIL" not in line or "VERDICT" in line.upper():
            continue
        for seg in re.split(r"\s{2,}", line.strip()):
            m = re.match(r"([A-Za-z0-9_\-/ ]+?):\s*FAIL\b", seg)
            if m: hits.append(m.group(1).strip())
    if re.search(r"platoon cruising:\s*NO", txt): hits.append("not-cruising")
    if re.search(r"tail is V1:\s*False", txt): hits.append("tail-not-V1")
    if re.search(r"rejoin plan:\s*FAIL", txt): hits.append("rejoin-plan")
    if re.search(r"REJOIN did NOT occur", txt): hits.append("no-rejoin")
    if re.search(r"inserted:\s*FAIL", txt) and re.search(r"needed\s*>=\s*[\d.]+\s*m", txt): hits.append("slot-too-small")
    if collided(txt): hits.append("collision")
    return ", ".join(dict.fromkeys(hits))

def f(v):
    return v if v not in (None, "") else "-"

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--strategy", default="baseline", help="which strategy's metrics table to print")
    args = ap.parse_args()
    if not os.path.isdir(LOGDIR):
        print(f"[parse_suite] no suite_logs/ at {LOGDIR}"); return 1

    grid = {sc: {} for sc in SCEN_ORDER}
    rows = []
    for st in STRATS:
        for sc in SCEN_ORDER:
            fp = os.path.join(LOGDIR, f"{st}__{sc}.txt")
            if not os.path.exists(fp):
                continue
            txt = read(fp)
            v = verdict_of(txt)
            grid[sc][st] = v
            row = {"strategy": st, "scenario": sc, "verdict": v,
                   "collision": "yes" if collided(txt) else "no",
                   "fallback": fallback_of(txt),
                   "fail_reason": fail_reason(txt) if v == "FAIL" else ""}
            for name, pat in PATTERNS.items():
                mm = re.search(pat, txt, re.IGNORECASE)
                row[name] = mm.group(1) if mm else ""
            rows.append(row)

    # ---- PASS/FAIL grid ----
    print("=" * 100)
    print("  RESULTS MATRIX  (rows = scenario, cols = strategy)")
    print("=" * 100)
    print("  %-16s" % "scenario" + "".join(f"{s[:9]:>11s}" for s in STRATS))
    print("  " + "-" * (16 + 11 * len(STRATS)))
    npass = {s: 0 for s in STRATS}; ntot = {s: 0 for s in STRATS}
    for sc in SCEN_ORDER:
        line = "  %-16s" % SCEN_SHORT.get(sc, sc)
        for s in STRATS:
            vv = grid[sc].get(s, "-")
            if vv != "-": ntot[s] += 1
            if vv == "PASS": npass[s] += 1
            line += f"{vv:>11s}"
        print(line)
    print("  " + "-" * (16 + 11 * len(STRATS)))
    print("  %-16s" % "PASS / run" + "".join(f"{f'{npass[s]}/{ntot[s]}':>11s}" for s in STRATS))

    # ---- quantitative metrics table for one strategy ----
    st = args.strategy
    print("\n" + "=" * 100)
    print(f"  QUANTITATIVE METRICS  (strategy = {st})")
    print("=" * 100)
    hdr = ("scenario", "detect(s)", "promote(s)", "rejoin(s)", "handshk(ms)", "maneuver(s)",
           "min gap(m)", "collision", "fallback", "result")
    print("  %-15s %-9s %-10s %-9s %-11s %-11s %-10s %-9s %-10s %-6s" % hdr)
    print("  " + "-" * 104)
    by = {(r["strategy"], r["scenario"]): r for r in rows}
    for sc in SCEN_ORDER:
        r = by.get((st, sc))
        if not r:
            continue
        print("  %-15s %-9s %-10s %-9s %-11s %-11s %-10s %-9s %-10s %-6s" % (
            SCEN_SHORT.get(sc, sc), f(r["detect_lat_s"]), f(r["promote_lat_s"]), f(r["rejoin_lat_s"]),
            f(r["handshake_ms"]), f(r["maneuver_s"]), f(r["min_gap_m"]), r["collision"],
            r["fallback"], r["verdict"]))
    print("  " + "-" * 104)
    print("  (blank = metric not reported by that scenario)")

    fails = [r for r in rows if r["verdict"] == "FAIL"]
    if fails:
        print("\n  FAILURES (why):")
        for r in fails:
            print(f"   {r['strategy']:10s} x {r['scenario']:26s} -> {r['fail_reason'] or 'see log'}")

    # ---- CSVs ----
    with open(os.path.join(HERE, "suite_pass_matrix.csv"), "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["scenario"] + STRATS)
        for sc in SCEN_ORDER:
            w.writerow([sc] + [grid[sc].get(s, "-") for s in STRATS])
    if rows:
        keys = ["strategy", "scenario", "verdict", "collision", "fallback", "fail_reason"] + list(PATTERNS.keys())
        with open(os.path.join(HERE, "suite_metrics_long.csv"), "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)
    print("\n  wrote: suite_pass_matrix.csv , suite_metrics_long.csv")
    print("=" * 100)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())