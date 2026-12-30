#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
run_mc_v2.py  --  the Monte-Carlo campaigns still needed after the 2026-11-28 fixes (runs on YOUR PC, Chrono).

Stages (each one is an existing Monte-Carlo script; logs go to mc_logs/, result files are never overwritten):
  smoke    2 seeds of everything below: checks that it all runs on this PC (do this first)
  ss       string stability: baseline vs sscacc over the 5 CHRONO-7 conditions, fresh seeds 301-320 (200 runs)
  recheck  the headline CHRONO-8 campaign again with the corrected windows (4 modes x 5 conditions x 20 seeds
           = 400 runs) - only needed if the thesis quotes Monte-Carlo minimum gaps / velocity amplitudes
  emv      EMV pre-emption, baseline vs sscacc, beacon on+off, 20 seeds (80 runs)
  all      ss + recheck + emv
  ccp      item 4: the learned continuous time-gap policy vs the CHRONO-6 law (baseline) and the 3-band RL (marl)
           over the 5 CHRONO-7 conditions, seeds 301-320 (300 runs)
  ccp-stress  item 4: V2V blackout + leader hard brake with the ACC fallback (envelope study 'stress', 20 seeds)
           and per-packet jitter 50/100/200 ms (10 seeds), follower law cacc / marl / ccp (300 runs)
  ccp-smoke   2 seeds of 'ccp' + 'ccp-stress' (checks they run on this PC; ~60 short runs)
  upgrade     controller upgrades (PLATOON-X_Controller_Upgrades.md): ACC fallback as it is ('+acc') vs the upgraded one
              ('+acc2') vs none, follower gap policy CHRONO-6 law and ccp, campaigns stress (20 seeds), stress-early,
              bursty, slowlink, gpsjump (10 seeds each) - 360 runs
  upgrade-law sscacc_u (string-stable CACC with the commanded acceleration broadcast) on the five CHRONO-7 links, seeds
              301-320 (100 runs), and the law closing at 0.02 s/s on slowlink + bursty (40 runs)
  upgrade-smoke  1 seed of every upgrade campaign (checks they run on this PC)
  refine      refinements R1 + R2 ('+acc3', fallback2.FallbackV3) on the five upgrade campaigns for the CHRONO-6 law
              and ccp (only the new arm; paired by seed with the upg_v1 runs) - 120 runs; R3 ('sscacc_u2') on the
              five CHRONO-7 links (paired with sscacc_u_v1) - 100 runs
  refine-smoke   1 seed of every refine campaign (15 runs)

    python run_mc_v2.py smoke --jobs 4
    python run_mc_v2.py ss --jobs 8
    python run_mc_v2.py all --jobs 8
    python run_mc_v2.py ccp --jobs 8          (then: python run_mc_v2.py ccp-stress --jobs 8)
    python run_mc_v2.py upgrade-smoke --jobs 4   then   python run_mc_v2.py upgrade --jobs 8   and   upgrade-law
    python run_mc_v2.py refine-smoke --jobs 4    then   python run_mc_v2.py refine --jobs 8

Collision counts and RMS spacing errors of the earlier campaigns are NOT affected by the window issue and do
not need re-running (see PLATOON-X_Handoff.md section 61).
"""
import argparse
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def stages(jobs, smoke):
    n = 2 if smoke else 20
    tag = "smoke" if smoke else "v2"
    return {
        "ss": [sys.executable, "montecarlo_strategies.py", "--strategies", "baseline,sscacc", "--seeds", str(n),
               "--seed0", "301", "--jobs", str(jobs), "--tag", f"ss_{tag}"],
        "recheck": [sys.executable, "chrono8_montecarlo.py", "--seeds", str(n), "--seed0", "301", "--jobs", str(jobs),
                    "--tag", tag],
        "emv": [sys.executable, "montecarlo_emv.py", "--strategies", "baseline,sscacc", "--seeds", str(n),
                "--seed0", "301", "--jobs", str(jobs), "--tag", f"ss_{tag}"],
        "ccp": [sys.executable, "montecarlo_strategies.py", "--strategies", "baseline,marl,ccp", "--seeds", str(n),
                "--seed0", "301", "--jobs", str(jobs), "--tag", "ccp_smoke" if smoke else "ccp_v1"],
    }


def upgrade(jobs, smoke):
    """Upgraded fallback vs the current one vs none, for the CHRONO-6 law and ccp."""
    out = []
    arms = "adaptive+dc,adaptive+dc+acc,adaptive+dc+acc2"
    tag = "upg_smoke" if smoke else "upg_v1"
    for ctl in ("cacc", "ccp"):
        for camp, n in (("stress", 20), ("stress-early", 10), ("bursty", 10), ("slowlink", 10), ("gpsjump", 10)):
            out.append((f"upg-{camp}-{ctl}", [sys.executable, "chrono_envelope_study.py", "--campaign", camp,
                                               "--arms-list", arms, "--controller", ctl,
                                               "--seeds", str(1 if smoke else n), "--seed-start", "301",
                                               "--jobs", str(jobs), "--tag", tag]))
    return out


def upgrade_law(jobs, smoke):
    """U5: sscacc with commanded-acceleration feed-forward; U4: the law closing slowly."""
    out = [("upg-sscacc_u", [sys.executable, "montecarlo_strategies.py", "--strategies", "sscacc_u",
                             "--seeds", "1" if smoke else "20", "--seed0", "301", "--jobs", str(jobs),
                             "--tag", "sscacc_u_smoke" if smoke else "sscacc_u_v1"])]
    for camp in ("slowlink", "bursty"):
        out.append((f"upg-close002-{camp}", [sys.executable, "chrono_envelope_study.py", "--campaign", camp,
                                             "--arms-list", "adaptive+dc,adaptive+dc+acc2", "--controller", "cacc",
                                             "--set", "C6.HDOT_DN=0.02", "--seeds", "1" if smoke else "10",
                                             "--seed-start", "301", "--jobs", str(jobs),
                                             "--tag", "close002_smoke" if smoke else "close002_v1"]))
    return out


def refine(jobs, smoke):
    """R1 + R2 ('+acc3') on the upgrade campaigns (new arm only, same seeds as upg_v1); R3 ('sscacc_u2')."""
    out = []
    tag = "ref_smoke" if smoke else "ref_v1"
    for ctl in ("cacc", "ccp"):
        for camp, n in (("stress", 20), ("stress-early", 10), ("bursty", 10), ("slowlink", 10), ("gpsjump", 10)):
            out.append((f"ref-{camp}-{ctl}", [sys.executable, "chrono_envelope_study.py", "--campaign", camp,
                                               "--arms-list", "adaptive+dc+acc3", "--skip-base", "--controller", ctl,
                                               "--seeds", str(1 if smoke else n), "--seed-start", "301",
                                               "--jobs", str(jobs), "--tag", tag]))
    out.append(("ref-sscacc_u2", [sys.executable, "montecarlo_strategies.py", "--strategies", "sscacc_u2",
                                  "--seeds", "1" if smoke else "20", "--seed0", "301", "--jobs", str(jobs),
                                  "--tag", "sscacc_u2_smoke" if smoke else "sscacc_u2_v1"]))
    return out


def ccp_stress(jobs, smoke):
    """Envelope-study campaigns for item 4 (blackout + brake with the ACC fallback; jitter)."""
    n_s, n_j = (2, 1) if smoke else (20, 10)
    tag = "smoke" if smoke else "v1"
    out = []
    for ctl in ("cacc", "marl", "ccp"):
        out.append((f"ccp-stress-{ctl}", [sys.executable, "chrono_envelope_study.py", "--campaign", "stress",
                                         "--arms-list", "adaptive+dc,adaptive+dc+acc", "--controller", ctl,
                                         "--seeds", str(n_s), "--seed-start", "301", "--jobs", str(jobs),
                                         "--tag", f"ccp_{tag}"]))
        out.append((f"ccp-jitter-{ctl}", [sys.executable, "chrono_envelope_study.py", "--campaign", "jitter",
                                         "--arms-list", "adaptive+dc,adaptive+dc+acc", "--controller", ctl,
                                         "--seeds", str(n_j), "--seed-start", "301", "--jobs", str(jobs),
                                         "--tag", f"ccp_{tag}"]))
    return out


def run(name, cmd):
    os.makedirs(os.path.join(HERE, "mc_logs"), exist_ok=True)
    log = os.path.join(HERE, "mc_logs", f"{name}_{time.strftime('%Y%m%d_%H%M%S')}.txt")
    print(f"\n=== {name}: {' '.join(cmd[1:])}\n    log: {os.path.relpath(log, HERE)}", flush=True)
    t0 = time.time()
    env = dict(os.environ, PYTHONUNBUFFERED="1")     # the child's progress lines arrive live (not at the end)
    n_done = 0
    with open(log, "w", encoding="utf-8") as fh:
        p = subprocess.Popen(cmd, cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             encoding="utf-8", errors="replace", env=env)
        for line in p.stdout:
            fh.write(line)
            fh.flush()                                  # the log file shows progress while the stage runs
            if line.lstrip().startswith("done "):       # envelope study: one line per finished run
                n_done += 1
                if n_done % 10 == 0:
                    print(f"   ... {n_done} runs done   elapsed {(time.time() - t0) / 60:.1f} min", flush=True)
            if any(k in line for k in ("...", "RESULTS", "SAFETY", "TOTAL", "wrote", "CSV", "error", "FAIL")):
                print("   " + line.rstrip(), flush=True)
        rc = p.wait()
    print(f"=== {name} finished in {(time.time() - t0) / 60:.1f} min, exit code {rc}", flush=True)
    return rc


def main():
    ap = argparse.ArgumentParser(description="remaining Monte-Carlo campaigns (Chrono, your PC)")
    ap.add_argument("stage", choices=["smoke", "ss", "recheck", "emv", "all", "ccp", "ccp-stress", "ccp-smoke",
                                      "upgrade", "upgrade-law", "upgrade-smoke", "refine", "refine-smoke"])
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args()
    if a.stage == "smoke":
        todo = [(k, v) for k, v in stages(a.jobs, True).items() if k != "ccp"]
    elif a.stage == "ccp-smoke":                 # 2 seeds of the item-4 campaigns: checks they run on this PC
        todo = [("ccp", stages(a.jobs, True)["ccp"])] + ccp_stress(a.jobs, True)
    elif a.stage == "ccp-stress":
        todo = ccp_stress(a.jobs, False)
    elif a.stage == "upgrade":
        todo = upgrade(a.jobs, False)
    elif a.stage == "upgrade-law":
        todo = upgrade_law(a.jobs, False)
    elif a.stage == "upgrade-smoke":
        todo = upgrade(a.jobs, True) + upgrade_law(a.jobs, True)
    elif a.stage == "refine":
        todo = refine(a.jobs, False)
    elif a.stage == "refine-smoke":
        todo = refine(a.jobs, True)
    else:
        st = stages(a.jobs, False)
        todo = ([(k, v) for k, v in st.items() if k != "ccp"] if a.stage == "all" else [(a.stage, st[a.stage])])
    bad = 0
    for name, cmd in todo:
        bad += run(name, cmd) != 0
    print("\nall done" + (f" - {bad} stage(s) reported problems, see mc_logs/" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
