"""
campaign_tools.py - non-GUI helpers for the controller campaign window (campaign_gui.py).

  pre-checks over SSH (no motion): follower LiDAR gap to the rover ahead, leader path clearance;
  per-run metrics (gap_metrics + analyze_runs), cached in lab_results/;
  repeat statistics per (strategy, condition) with the agreed extra-runs rule (seed_check);
  automatic entries in PLATOON-X_RESULTS_LOG.md.

2026-12-07: run states that know what each plan expects (seed_check.run_state: an expected STOP of P8 / T10 is "AS
EXPECTED", a controller STOP is a result, a gate failure / operator / hardware stop is INVALID and is repeated);
statistics for every plan (cells = (arm, condition) of the plan's Run objects, so P6 / W2 / F1 work); window metrics
(gap_metrics v2v_odo_win) in the cache and the log entries; next_needed() for the GUI.
"""
from __future__ import annotations

import datetime
import json
import os
import re
import subprocess
import sys
import threading
from dataclasses import dataclass
from typing import Optional

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import analyze_runs as AR  # noqa: E402
import gap_metrics as GM  # noqa: E402
import orchestrator as OR  # noqa: E402
import seed_check as SC  # noqa: E402

RESULTS_LOG = os.path.abspath(os.path.join(KIT, "..", "..", "PLATOON-X_RESULTS_LOG.md"))
RESULTS_DIR = os.path.join(KIT, "lab_results")

GAP_MIN, GAP_MAX = 0.75, 1.05          # start gate (0.90 +- 0.15 m, LiDAR frame)
GAP_IDEAL = (0.87, 0.95)               # aim
GAP_SD_MAX_MM = 10.0                   # a steady view of the rover ahead
LEADER_CLEAR_MIN = 4.0                 # m of clear path ahead of R1 (3.0 m run + margin)
BATT_WARN, BATT_BLOCK = 10.6, 10.45    # V (start gate on the rovers is 10.4 V)
SSH_TIMEOUT = 40
METRICS_VERSION = 3          # bump when the metric code changes: cached results are then recomputed (3: window)
_METRICS_LOCK = threading.Lock()

LEADER_PATH_SCRIPT = r'''
import time, sys, math, json
sys.path.insert(0, ".")
from rover_lab import config as C
from rover_lab.lidar import LD19, _angdiff
hw = C.load("R1").hw
lid = LD19(hw); scans = []; orig = lid._on_scan
def grab(scan, now):
    scans.append(scan); orig(scan, now)
lid._on_scan = grab
lid.start(); time.sleep(2.5); lid.stop()
c, h = hw.fwd_center_deg, hw.fwd_half_deg
cone, path = [], []
for s in scans[-3:]:
    for a, d, i in s:
        off = _angdiff(a, c)
        if abs(off) <= h and 0.05 < d < 9:
            ahead, side = d * math.cos(math.radians(off)), d * math.sin(math.radians(off))
            cone.append(d)
            if abs(side) < 0.25:
                path.append(ahead)
print("PATH " + json.dumps({"path_clear_m": min(path) if path else None,
                            "cone_min_m": min(cone) if cone else None, "scans": len(scans)}))
'''


BATTERY_SCRIPT = r'''
import time, sys, json, statistics
sys.path.insert(0, ".")
from rover_lab import config as C
from rover_lab.esp32 import ESP32Link, battery_voltage
cfg = C.load(sys.argv[1])
esp = ESP32Link(cfg.hw.esp32_port, cfg.hw.esp32_baud, cfg.hw.esp32_init)
vals = []
try:
    if esp.start():
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5:
            esp.drive(0, 0)                       # motors held at zero the whole time
            tel, age = esp.latest()
            v = battery_voltage(tel)
            if v is not None and age < 0.5:
                vals.append(v)
            time.sleep(0.1)
finally:
    esp.stop()
    esp.close()
print("BATT " + json.dumps({"v": statistics.median(vals) if vals else None, "n": len(vals)}))
'''


@dataclass(frozen=True)
class Check:
    rover: str
    ok: bool
    text: str


def _ssh(cfg: dict, rover: str, cmd: str, stdin: Optional[str] = None) -> str:
    p = subprocess.run(OR.ssh_base(cfg, rover) + [cmd], input=stdin, capture_output=True, text=True,
                       timeout=SSH_TIMEOUT)
    if p.returncode != 0:
        raise RuntimeError((p.stderr or p.stdout).strip()[-300:] or f"ssh exit {p.returncode}")
    return p.stdout


def check_follower(cfg: dict, rover: str) -> Check:
    try:
        out = _ssh(cfg, rover, f"cd ~/{cfg['remote_dir']} && {OR.rover_python(cfg, rover)} "
                               f"hw_tests/lidar_probe.py --rover {rover} --seconds 3")
        line = next(ln for ln in out.splitlines() if ln.startswith("LIDAR "))
        d = json.loads(line[6:])
    except Exception as e:  # noqa: BLE001 - shown to the operator
        return Check(rover, False, f"probe failed: {e}")
    mean, sd = d.get("mean_m"), d.get("sd_mm")
    if mean is None:
        return Check(rover, False, "no valid LiDAR return ahead")
    ok = GAP_MIN <= mean <= GAP_MAX and (sd or 0) <= GAP_SD_MAX_MM
    hint = ""
    if mean < GAP_IDEAL[0]:
        hint = f" -> move {rover} BACK {100 * (0.90 - mean):.0f} cm"
    elif mean > GAP_IDEAL[1]:
        hint = f" -> move {rover} FORWARD {100 * (mean - 0.90):.0f} cm"
    unstable = "  UNSTABLE view" if (sd or 0) > GAP_SD_MAX_MM else ""
    return Check(rover, ok, f"gap {mean:.3f} m (sd {sd:.1f} mm){unstable}{hint}")


def check_leader(cfg: dict) -> Check:
    try:
        out = _ssh(cfg, "R1", f"cd ~/{cfg['remote_dir']} && {OR.rover_python(cfg, 'R1')} -",
                   stdin=LEADER_PATH_SCRIPT)
        d = json.loads(next(ln for ln in out.splitlines() if ln.startswith("PATH "))[5:])
    except Exception as e:  # noqa: BLE001
        return Check("R1", False, f"path check failed: {e}")
    path, cone = d.get("path_clear_m"), d.get("cone_min_m")
    if path is None:
        return Check("R1", False, "no return in R1's path within 9 m (put the board at 7 m)")
    ok = path >= LEADER_CLEAR_MIN
    near = f"; nearest object in cone {cone:.2f} m" if cone is not None else ""
    hint = "" if ok else " -> CLEAR R1's lane"
    return Check("R1", ok, f"path clear to {path:.2f} m (need {LEADER_CLEAR_MIN} m){near}{hint}")


def live_battery(cfg: dict, rover: str) -> Optional[float]:
    """Battery voltage now, read from the ESP32 telemetry over SSH (motors held at PWM 0). None if unreadable.
    Only while the rover is idle: the ESP32 serial port is busy during a run."""
    try:
        out = _ssh(cfg, rover, f"cd ~/{cfg['remote_dir']} && {OR.rover_python(cfg, rover)} - {rover}",
                   stdin=BATTERY_SCRIPT)
        d = json.loads(next(ln for ln in out.splitlines() if ln.startswith("BATT "))[5:])
        return float(d["v"]) if d.get("v") is not None else None
    except Exception:  # noqa: BLE001 - shown as "?" in the window
        return None


def last_batteries(logs_dir: str) -> dict[str, float]:
    """Battery at the end of the most recent run of each rover (from the run summaries)."""
    best: dict[str, tuple[float, float]] = {}
    for name in os.listdir(logs_dir):
        m = re.match(r".*_(R[123])_summary\.json$", name)
        if not m:
            continue
        path = os.path.join(logs_dir, name)
        try:
            with open(path, encoding="utf-8") as fh:
                v = json.load(fh).get("battery_end_v")
        except (OSError, ValueError):
            continue
        t = os.path.getmtime(path)
        if v and (m[1] not in best or t > best[m[1]][0]):
            best[m[1]] = (t, float(v))
    return {r: v for r, (_, v) in best.items()}


def run_status(logs_dir: str, run_id: str) -> str:
    """'DONE' (all rovers DONE), 'PROBLEM' (logs exist, not all DONE) or '' (not run). Old interface: the GUI now uses
    run_state(), which knows the plan's expectations."""
    sums = [os.path.join(logs_dir, f"{run_id}_{r}_summary.json") for r in ("R1", "R2", "R3")]
    if not any(os.path.exists(p) for p in sums):
        return ""
    return "DONE" if SC.done(os.path.join(logs_dir, run_id)) else "PROBLEM"


FINISHED = ("DONE", "AS EXPECTED", "STOP", "CHECK")      # a result exists: not offered again by "NEXT pending"


def run_state(logs_dir: str, run) -> str:
    """State of a campaigns.Run in the log folder (see seed_check.run_state)."""
    return SC.run_state(os.path.join(logs_dir, run.run_id), run.rovers, run.check)


def next_needed(logs_dir: str, runs: list, rows: Optional[list] = None):
    """First run of the (ordered) list that still needs doing: not run yet or INVALID, and - for seeds above
    seed_check.MIN_N - only in cells whose verdict asks for more seeds (ADD SEEDS / NEED). Returns (run, skipped) with
    skipped = runs left out because their cell is complete or their logs are incomplete (for the message)."""
    import campaigns as CP
    verdict = {(r["strategy"], r["cond"]): r["verdict"] for r in (rows if rows is not None else cell_stats(logs_dir, runs))}
    skipped = {"cell complete": [], "logs incomplete (pull-all)": []}
    for run in runs:
        st = run_state(logs_dir, run)
        if st in FINISHED:
            continue
        if st == "INCOMPLETE":
            skipped["logs incomplete (pull-all)"].append(run.run_id)
            continue
        seed = CP.seed_of(run) or 0
        v = verdict.get(CP.cell_of(run), "")
        if (not getattr(run, "fixed", False) and seed > SC.MIN_N and len(run.rovers) > 1
                and not v.startswith(("ADD SEEDS", "NEED"))):
            skipped["cell complete"].append(run.run_id)
            continue
        return run, skipped
    return None, skipped


def run_metrics(logs_dir: str, run_id: str, refresh: bool = False) -> Optional[dict]:
    """Gap metrics (3 sources) + string / jerk / V2V numbers for a finished run; cached as JSON (thread-safe)."""
    with _METRICS_LOCK:
        return _run_metrics(logs_dir, run_id, refresh)


def _run_metrics(logs_dir: str, run_id: str, refresh: bool) -> Optional[dict]:
    os.makedirs(RESULTS_DIR, exist_ok=True)
    cache = os.path.join(RESULTS_DIR, f"campaign_{run_id}.json")
    if os.path.exists(cache) and not refresh:
        try:
            with open(cache, encoding="utf-8") as fh:
                cached = json.load(fh)
            if cached.get("metrics_version") == METRICS_VERSION:
                return cached
        except (OSError, ValueError):
            pass                                            # unreadable cache -> recompute
    base = os.path.join(logs_dir, run_id)
    files = [f"{base}_{r}.csv" for r in ("R1", "R2", "R3")]
    if not all(os.path.exists(f) for f in files):
        return None
    gm = {r: GM.follower(base, r) for r in ("R2", "R3")}
    try:
        ar = AR.analyse_run(files)
    except Exception as e:  # noqa: BLE001 - keep the gap metrics even if this part fails
        ar = {"error": repr(e)}
    sums = {}
    for r in ("R1", "R2", "R3"):
        try:
            with open(f"{base}_{r}_summary.json", encoding="utf-8") as fh:
                s = json.load(fh)
        except (OSError, ValueError):
            s = {}
        sums[r] = {k: s.get(k) for k in ("outcome", "reason", "distance_m", "min_lidar_gap_m",
                                         "battery_start_v", "battery_end_v", "overruns", "loop_ms_p99")}
    out = dict(metrics_version=METRICS_VERSION, run_id=run_id, gap=gm, summaries=sums,
               analyze={k: v for k, v in ar.items() if isinstance(v, (int, float, str)) or v is None})
    tmp = cache + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(out, fh, indent=1)
    os.replace(tmp, cache)                                  # atomic: never a half-written cache
    return out


def _f(x, fmt: str = "{:.3f}") -> str:
    return fmt.format(x) if isinstance(x, (int, float)) else "-"


def log_entry(run_id: str, result: dict, met: Optional[dict], checks: list[Check]) -> str:
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    verdict = "AS EXPECTED" if not result.get("problems") else "CHECK: " + "; ".join(result["problems"])
    lines = [f"\n### {now} — `{run_id}` → **{verdict}** (campaign GUI)\n"]
    if checks:
        lines.append("Pre-check: " + "; ".join(f"{c.rover} {'OK' if c.ok else 'FAIL'} {c.text}" for c in checks)
                     + "\n")
    lines.append("| Rover | Outcome | Reason | Distance | Min LiDAR gap | Battery end |\n|---|---|---|---|---|---|")
    for r, s in (result.get("summaries") or {}).items():
        lines.append(f"| {r} | {s.get('outcome')} | {str(s.get('reason'))[:40]} | {_f(s.get('dist'))} m | "
                     f"{_f(s.get('min_gap'))} m | {_f(s.get('battery'), '{:.2f}')} V |")
    if met:
        g, a = met["gap"], met["analyze"]
        lines.append("\n| Follower | Modes | RMS V2V/odometry | RMS LiDAR (spikes removed) | Min gap (odometry) | "
                     "RMS window | Min gap window |\n|---|---|---|---|---|---|---|")
        for r in ("R2", "R3"):
            w = g[r].get("v2v_odo_win") or {}
            lines.append(f"| {r} | {g[r]['mode_share_pct']} | {_f(g[r]['v2v_odo'].get('rms'))} m | "
                         f"{_f(g[r]['lidar_clean'].get('rms'))} m | {_f(g[r]['v2v_odo'].get('min_gap'))} m | "
                         f"{_f(w.get('rms'))} m | {_f(w.get('min_gap'))} m |")
        ws = g["R2"].get("window_s")
        if ws:
            lines.append(f"\nWindow: {ws[0]:.0f} s after START to the leader's final stop ({ws[1]:.1f} s).")
        lines.append(f"\nString ratios R2/R1 {_f(a.get('string_R2_R1_peak'))}, R3/R2 {_f(a.get('string_R3_R2_peak'))}; "
                     f"jerk RMS R2 {_f(a.get('R2_jerk_rms'))}, R3 {_f(a.get('R3_jerk_rms'))}; "
                     f"V2V age mean R2 {_f(a.get('R2_age_mean_ms'), '{:.0f}')} ms, "
                     f"R3 {_f(a.get('R3_age_mean_ms'), '{:.0f}')} ms.")
        lines.append(f"Files: `lab_kit/lab_logs/{run_id}_*`, `lab_kit/lab_results/campaign_{run_id}.json`.")
    return "\n".join(lines) + "\n"


def append_log(text: str) -> None:
    header = "\n---\n\n## 4. Campaign runs (written automatically by `laptop/campaign_gui.py`)\n"
    existing = ""
    if os.path.exists(RESULTS_LOG):
        with open(RESULTS_LOG, encoding="utf-8") as fh:
            existing = fh.read()
    with open(RESULTS_LOG, "a", encoding="utf-8") as fh:
        if "## 4. Campaign runs" not in existing:
            fh.write(header)
        fh.write(text)


def stop_reason(logs_dir: str, run_id: str) -> str:
    """First rover that did not finish DONE, with its reason (e.g. 'R2 V2V_TIMEOUT (0.673s)')."""
    for r in ("R1", "R2", "R3"):
        try:
            with open(os.path.join(logs_dir, f"{run_id}_{r}_summary.json"), encoding="utf-8") as fh:
                s = json.load(fh)
        except (OSError, ValueError):
            continue
        if s.get("outcome") != "DONE":
            return f"{r} {s.get('reason')}"
    return "?"


def cell_stats(logs_dir: str, runs="p9nl", key: str = "v2v_odo") -> list[dict]:
    """Per (arm, cond) of a plan: n, mean and 95 % CI of the follower RMS (R2, R3), verdict, overlaps.
    runs = the plan's campaigns.Run objects (any plan), or - old interface - a run-id prefix such as "p9nl"."""
    import campaigns as CP
    if isinstance(runs, str):
        runs = CP.plan(runs.upper(), seeds=list(range(1, 11)))

    def metric(base: str, r: str):
        met = run_metrics(logs_dir, os.path.basename(base))
        return ((met or {}).get("gap", {}).get(r, {}).get(key) or {}).get("rms")
    return SC.summarise(SC.collect_runs(logs_dir, [r for r in runs if len(r.rovers) > 1], metric=metric))
