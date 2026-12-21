#!/usr/bin/env python3
"""
test_lab_sil.py - end-to-end software-in-the-loop checks of the rover runtime (about 4 min on a PC).

The real RoverNode code (safety layer, V2V over real UDP on localhost, logging, clock sync) runs three simulated rovers
whose plant is deliberately NOT the controller's calibration. Checks:
  1  P5 cruise driven by the LAB ORCHESTRATOR's Operator (heartbeat, START, live status): all DONE, gaps > 0.35 m
  2  P8 blackout + leader brake: fallback on -> rides through on the LiDAR; off -> P4 V2V_TIMEOUT STOP (safe)
  3  T8 position fault: the refined switching corrects (+corr cycles) and the gap holds
  4  E-stop burst at 5 s: every rover STOP OPERATOR_ESTOP, motors zeroed from the operator thread (ack timing)
  5  operator heartbeat lost at 5 s: every rover STOP OPERATOR_LINK_LOST within 1 s + 1 cycle
  6  T0 fault injection, solo: frozen LiDAR -> LIDAR_MISSING_OR_STALE
  7  C5: PWM steps + analyze_runs pwmfit recovers the simulated motor map (k 275, deadband 12) within 10 %
  8  analyze_runs builds the per-run table and the mean +- CI summary from these logs
  9  orchestrator SSH plumbing with a fake ssh / scp (Linux / macOS only): tagged lines + log fetch
 10  gyro bias off by 6 LSB from the configured one: re-measured at standstill, yaw = 0 at START, no heading drift
    python tests/test_lab_sil.py
"""
from __future__ import annotations

import glob
import os
import shutil
import stat
import sys
import tempfile
import time

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)
sys.path.insert(0, os.path.join(KIT, "sil"))
sys.path.insert(0, os.path.join(KIT, "laptop"))

import analyze_runs as AR  # noqa: E402
import orchestrator as OR  # noqa: E402
import rover_evidence as RE  # noqa: E402
import sil_platoon as S  # noqa: E402

LOG = tempfile.mkdtemp(prefix="lab_sil_")
RES = []


def check(name, ok, detail=""):
    RES.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


def common(run_id, *extra):
    return ["--run-id", run_id, "--log-dir", LOG, "--quiet", "--distance", "2.6"] + list(extra)


def outcomes(res):
    return {n: ((s or {}).get("outcome"), str((s or {}).get("reason", ""))[:40]) for n, s in res["summaries"].items()}


def op_factory(ov, rovers):
    cfg = dict(OR.DEFAULT_CFG, rovers={n: "127.0.0.1" for n in rovers},
               op_ports={n: ov[n]["op_port"] for n in rovers}, status_port=S.STATUS_PORT, bind_ip="127.0.0.1")
    return OR.Operator(cfg)


def t1():
    c = common("sil_p5_cruise", "--profile", "cruise", "--strategy", "baseline", "--adaptive", "off", "--envelope",
               "off", "--fallback", "off")
    res = S.run({n: c for n in ("R1", "R2", "R3")}, op_factory=op_factory, timeout=70)
    o = outcomes(res)
    ok = all(v[0] == "DONE" for v in o.values()) and not res["contact"] and min(res["true_min_gap"].values()) > 0.35
    ok &= set(res["status"]) == {"R1", "R2", "R3"}
    check("1  P5 cruise via the orchestrator Operator: all DONE, gaps > 0.35 m, live status from all", ok,
          f"({o}, true min gap {res['true_min_gap']}, status from {sorted(res['status'])})")


def t2():
    out = {}
    for fb in ("on", "off"):
        c = common(f"sil_p8_fb{fb}", "--profile", "blackout-brake", "--brake-at", "8.5", "--brake-decel", "-0.30",
                   "--fallback", fb)
        f = ["--inject-blackout", "8.0,2.5", "--seed", "2"]
        out[fb] = S.run({"R1": c, "R2": c + f, "R3": c + f}, timeout=70)
    on, off = outcomes(out["on"]), outcomes(out["off"])
    ok = all(v[0] == "DONE" for v in on.values()) and not out["on"]["contact"]
    ok &= on["R2"][0] == "DONE" and off["R2"][0] == "STOP" and "V2V_TIMEOUT" in off["R2"][1]
    ok &= off["R1"][0] == "DONE" and not out["off"]["contact"]
    sw = RE.analyse_switch(RE.read_log(os.path.join(LOG, "sil_p8_fbon_R2.csv")))
    ok &= sw["switches"] >= 1 and sw["verdict"] == "PASS"
    check("2  P8 blackout + brake: fallback on rides through (switch by age), off -> V2V_TIMEOUT STOP", ok,
          f"(on {on}, true min {out['on']['true_min_gap']}; off {off}; switch latency {sw['switch_latency_max_s']} s)")


def t3():
    c = common("sil_t8_pos", "--profile", "cruise")
    res = S.run({"R1": c + ["--fault", "pos", "--fault-start", "5", "--fault-len", "6", "--fault-size", "0.5"],
                 "R2": c, "R3": c}, timeout=70)
    sw = RE.analyse_switch(RE.read_log(os.path.join(LOG, "sil_t8_pos_R2.csv")))
    ok = all(v[0] == "DONE" for v in outcomes(res).values()) and sw["corr_cycles"] > 20
    ok &= min(res["true_min_gap"].values()) > 0.7
    check("3  T8 position fault: +corr engages, gap holds", ok,
          f"(corr cycles {sw['corr_cycles']}, true min gap {res['true_min_gap']})")


def t4():
    c = common("sil_estop", "--profile", "cruise")
    res = S.run({n: c for n in ("R1", "R2", "R3")}, estop_at=5.0, timeout=40)
    o = outcomes(res)
    ack = [a for a in res["acks"] if a.get("type") == "ESTOP_ACK" and a.get("rx_to_zero_ms") is not None]
    ok = all(v[0] == "STOP" and "OPERATOR_ESTOP" in v[1] for v in o.values()) and len(ack) >= 3
    ok &= all(0 <= a["rx_to_zero_ms"] < 20 for a in ack)
    check("4  E-stop burst: all STOP OPERATOR_ESTOP; zero command from the operator thread", ok,
          f"({o}; rover rx->zero ms {[a['rx_to_zero_ms'] for a in ack][:3]})")


def t5():
    c = common("sil_hbloss", "--profile", "cruise")
    res = S.run({n: c for n in ("R1", "R2", "R3")}, hb_stop_at=5.0, timeout=40)
    o = outcomes(res)
    lat = []
    for n in ("R1", "R2", "R3"):
        rows = RE.read_log(os.path.join(LOG, f"sil_hbloss_{n}.csv"))["rows"]
        st = next((r for r in rows if r.get("safety_state") == "STOP"), None)
        lat.append(st and st.get("hb_age"))
    ok = all(v[0] == "STOP" and "OPERATOR_LINK_LOST" in v[1] for v in o.values())
    ok &= all(x is not None and 1.0 < x <= 1.25 for x in lat)
    check("5  heartbeat lost: all STOP OPERATOR_LINK_LOST within 1 s + 1 cycle", ok, f"({o}; heartbeat age at STOP {lat})")


def t6():
    c = common("sil_t0_lidar", "--solo", "--profile", "hold", "--hold-pwm", "40", "--duration", "8",
               "--sw-fault", "lidar_freeze@3", "--heartbeat", "off", "--autostart", "1")
    res = S.run({"R2": c}, heartbeat=False, timeout=30)
    s = res["summaries"]["R2"]
    ok = s["outcome"] == "STOP" and "LIDAR_MISSING_OR_STALE" in s["reason"]
    check("6  T0 frozen LiDAR -> LIDAR_MISSING_OR_STALE", ok, f"({s['reason']})")


def t7():
    for k in (1, 2):
        c = ["--run-id", f"c5_R2_pwmsteps_r{k}", "--log-dir", LOG, "--quiet", "--solo", "--profile", "pwmsteps",
             "--distance", "3.5", "--heartbeat", "off", "--autostart", "0.5"]
        S.run({"R2": c}, heartbeat=False, timeout=60)
    import contextlib
    import io
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        AR.main(["pwmfit", "--rover", "R2", "--logs", LOG])
    line = next((x for x in buf.getvalue().splitlines() if x.startswith("FIT R2")), "")
    try:
        db = float(line.split("PWM = ")[1].split(" +")[0])
        k = float(line.split("+ ")[1].split(" *")[0])
    except (IndexError, ValueError):
        db = k = float("nan")
    ok = abs(k - 275.0) / 275.0 < 0.10 and abs(db - 12.0) < 4.0
    check("7  C5 PWM steps + pwmfit recover the simulated motor map (k 275, deadband 12)", ok, f"({line.strip()})")


def t8():
    out = os.path.join(LOG, "results")
    import contextlib
    import io
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = AR.main(["runs", "--logs", LOG, "--out", out])
    md = glob.glob(os.path.join(out, "runs_all_summary.md"))
    rows = open(glob.glob(os.path.join(out, "runs_all.csv"))[0]).read().count("\n") - 1 if md else 0
    ok = rc == 0 and md and rows >= 8
    check("8  analyze_runs: per-run table + mean +- CI summary", ok, f"({rows} runs)")


def t9():
    if os.name == "nt" or shutil.which("bash") is None:
        check("9  orchestrator SSH plumbing (fake ssh / scp)", True, "(skipped on Windows)")
        return
    tmp = tempfile.mkdtemp(prefix="fake_ssh_")
    home = os.path.join(tmp, "home")               # fake rover home with a COPY of the kit (nothing written to the kit)
    shutil.copytree(KIT, os.path.join(home, "platoonx_lab"),
                    ignore=shutil.ignore_patterns("logs", "lab_logs", "lab_results", "__pycache__", "*.zip", ".git"))
    for name, body in (
            ("ssh", "import os,subprocess,sys\na=[x for x in sys.argv[1:]]\ncmd=a[-1]\n"
                    f"sys.exit(subprocess.call(['bash','-c',cmd],cwd={home!r}))\n"),
            ("scp", "import glob,os,shutil,sys\na=[x for x in sys.argv[1:] if not x.startswith('-') and '=' not in x]\n"
                    f"src,dst=a[-2],a[-1]\npat=os.path.join({home!r},src.split(':',1)[1])\n"
                    "fs=glob.glob(pat)\n[shutil.copy(f,dst) for f in fs]\nsys.exit(0 if fs else 1)\n")):
        p = os.path.join(tmp, name)
        with open(p, "w") as fh:
            fh.write(f"#!{sys.executable}\n" + body)
        os.chmod(p, os.stat(p).st_mode | stat.S_IEXEC)
    os.environ["PATH"] = tmp + os.pathsep + os.environ["PATH"]
    cfg = dict(OR.DEFAULT_CFG, logs_dir=os.path.join(tmp, "laptop_logs"), remote_dir="platoonx_lab")
    os.makedirs(cfg["logs_dir"])
    p = OR.RoverProc(cfg, "R2", ["hw_tests/compute_load.py"], os.path.join(cfg["logs_dir"], "c.txt"))
    p.wait(timeout=120)
    p._th.join(timeout=2)
    marker = os.path.join(home, "platoonx_lab", "logs", "zz_fetch_test_R2.csv")
    os.makedirs(os.path.dirname(marker), exist_ok=True)
    with open(marker, "w") as fh:
        fh.write("t\n1\n")
    got = OR.fetch(cfg, "R2", "zz_fetch_test_R2*", cfg["logs_dir"])
    ok = bool(p.tagged.get("COMPUTE")) and got and os.path.exists(os.path.join(cfg["logs_dir"], "zz_fetch_test_R2.csv"))
    check("9  orchestrator SSH plumbing: remote command + tagged output + log fetch (fake ssh / scp)", ok,
          f"(COMPUTE ok {p.tagged.get('COMPUTE', {}).get('ok')}, fetch {got})")
    shutil.rmtree(tmp, ignore_errors=True)


def t10():
    """The gyro bias drifts with temperature; with the 0.15 deg/s deadband a few LSB of error would integrate while
    the rover waits in STANDBY. The node re-measures the bias at standstill and starts the heading from 0."""
    w = S.SimWorld(names=["R2"])
    true_bias = w.r["R2"].bias + 6.0                     # 6 LSB = 0.37 deg/s away from rover_lab/config.py
    w.r["R2"].bias = true_bias
    c = ["--run-id", "sil_t10_gyro", "--log-dir", LOG, "--quiet", "--solo", "--profile", "hold", "--hold-pwm", "35",
         "--duration", "6", "--heartbeat", "off", "--autostart", "3"]
    res = S.run({"R2": c}, world=w, heartbeat=False, timeout=40)
    s = res["summaries"]["R2"] or {}
    ev = next((e for e in s.get("events", []) if e.get("event") == "START"), {})
    rows = RE.read_log(os.path.join(LOG, "sil_t10_gyro_R2.csv"))["rows"]
    yaw_end = rows[-1].get("yaw_deg") if rows else None
    ok = s.get("outcome") == "DONE" and str(ev.get("gyro_bias_src", "")).startswith(("gate window", "standby"))
    # 2026-12-21: limit 1.5 -> 3.0 LSB (test only; node.py unchanged). The SIL starts after ~0.5 s of STANDBY, so the
    # 12-13-sample gate-window median is used; with the sim's 3-LSB gyro noise its error has SD ~1.04 LSB (measured
    # 1.02 LSB over 38 seeded runs), so 1.5 LSB (~1.5 SD) failed by chance (3 of 41 runs, deployed kit and dev copy
    # alike). 3.0 LSB = half the injected 6-LSB offset (the estimate is nearer the true bias than the stale config
    # value) and ~3 SD (expected chance failure ~0.5 % per run). The yaw-drift limit below is unchanged.
    ok &= ev.get("gyro_bias") is not None and abs(ev["gyro_bias"] - true_bias) < 3.0
    ok &= yaw_end is not None and abs(yaw_end) < 2.0
    check("10 gyro bias 6 LSB off: re-measured at standstill (gate window), yaw 0 at START, no heading drift", ok,
          f"(bias used {ev.get('gyro_bias')} LSB from {ev.get('gyro_bias_src')}, true {true_bias:.2f}; "
          f"yaw in STANDBY {ev.get('yaw_standby_deg')} deg, at the end {yaw_end} deg)")


def main():
    t0 = time.time()
    for t in (t1, t2, t3, t4, t5, t6, t7, t8, t9, t10):
        try:
            t()
        except Exception as e:                               # a crash is a FAIL, not an abort
            check(t.__name__, False, f"EXCEPTION {e!r}")
    print(f"\nLAB SIL: {'ALL PASS' if all(RES) else 'SOME FAIL'} ({sum(RES)}/{len(RES)}) in {time.time() - t0:.0f} s; "
          f"logs {LOG}")
    return 0 if all(RES) else 1


if __name__ == "__main__":
    sys.exit(main())
