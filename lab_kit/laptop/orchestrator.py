#!/usr/bin/env python3
"""
orchestrator.py - run the week's rover experiments from the laptop (Windows / Linux / macOS, Python 3.8+, stdlib only).

It starts rover_main.py on R1, R2, R3 over SSH, waits until every rover is READY, keeps the operator heartbeat
running, sends START, watches the live status, E-stops on Ctrl+C, copies the logs back and checks each run.

One-time:   python laptop/orchestrator.py check-ssh          (key-based SSH to all rovers; see LAB_RUNBOOK.md)
            python laptop/orchestrator.py deploy             (copy this kit to every rover)
Every day:  python laptop/orchestrator.py preflight          (T0 on all rovers)
Plans:      python laptop/orchestrator.py plans              (list)
            python laptop/orchestrator.py plan P5            (run a plan; prompts before every run)
            python laptop/orchestrator.py plan P6 --seeds 1-5 --from p6_aon_coff_d100l5_s2
Tests:      python laptop/orchestrator.py probe --duration 60          (T3 / P5b native link)
            python laptop/orchestrator.py lidarcal --rover R2          (T4b, interactive)
            python laptop/orchestrator.py plan C5 --rovers R2 ; python laptop/analyze_runs.py pwmfit --rover R2 --write
            python laptop/orchestrator.py push-calib                   (calibration file -> rovers)
Panic:      python laptop/orchestrator.py estop                         (8x E-stop burst to every rover)
Settings: laptop/lab_config.json (created on first use: ssh user, remote folder, rover IPs).
"""
from __future__ import annotations

import argparse
import csv
import datetime
import io
import json
import os
import re
import shlex
import socket
import subprocess
import sys
import tarfile
import threading
import time
from typing import Dict, List, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
sys.path.insert(0, KIT)
sys.path.insert(0, HERE)

import campaigns as CP  # noqa: E402
from rover_lab import config as C  # noqa: E402
from rover_lab import rawlog as RL  # noqa: E402

CFG_FILE = os.path.join(HERE, "lab_config.json")
DEFAULT_CFG = {
    "ssh_user": "pi",
    "remote_dir": "platoonx_lab",
    "python": "python3",
    "logs_dir": os.path.join(KIT, "lab_logs"),
    "ssh_opts": ["-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "ServerAliveInterval=2",
                 "-o", "ServerAliveCountMax=4"],
    "rovers": {n: C.ROVERS[n]["ip"] for n in C.ORDER},
    "op_port": C.OP_PORT,
    "status_port": C.STATUS_PORT,
    "distance": CP.LANE_M,
}


def load_cfg() -> dict:
    cfg = dict(DEFAULT_CFG)
    if os.path.exists(CFG_FILE):
        with open(CFG_FILE) as fh:
            cfg.update(json.load(fh))
    else:
        with open(CFG_FILE, "w") as fh:
            json.dump({k: v for k, v in cfg.items() if k != "logs_dir"}, fh, indent=2)
        print(f"created {CFG_FILE} - check ssh_user (the login on the Pis) and the IPs")
    os.makedirs(cfg["logs_dir"], exist_ok=True)
    return cfg


# ----------------------------------------------------------------------------------------------------- operator
class Operator:
    """Heartbeat (5 Hz), START / STOP / ESTOP, and the live status of every rover (UDP 5010)."""

    def __init__(self, cfg: dict) -> None:
        self.cfg = cfg
        ports = cfg.get("op_ports") or {}                     # per-rover ports: only the SIL test uses them
        self.addrs = {n: (ip, int(ports.get(n, cfg["op_port"]))) for n, ip in cfg["rovers"].items()}
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((cfg.get("bind_ip", "0.0.0.0"), cfg["status_port"]))
        self.sock.settimeout(0.1)
        self.status: Dict[str, dict] = {}
        self.seen: Dict[str, float] = {}
        self.acks: List[dict] = []
        self.hb_on = False
        self.hb_targets: Optional[List[str]] = None
        self._run = True
        self._lock = threading.Lock()
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._hb, daemon=True).start()

    def _rx(self) -> None:
        while self._run:
            try:
                data, addr = self.sock.recvfrom(4096)
            except (socket.timeout, ConnectionResetError):
                continue
            except OSError:
                if not self._run:
                    break
                continue
            try:
                d = json.loads(data.decode())
            except Exception:
                continue
            if d.get("type") == "STATUS":
                self.status[d.get("rover")] = d
                self.seen[d.get("rover")] = time.monotonic()
            else:
                with self._lock:
                    self.acks.append(dict(d, t_rx=time.monotonic(), src=addr[0]))

    def _hb(self) -> None:
        n = 0
        while self._run:
            if self.hb_on:
                n += 1
                self.send(dict(type="HB", seq=n, status_port=self.cfg["status_port"]), self.hb_targets)
            time.sleep(0.2)

    def send(self, d: dict, rovers: Optional[List[str]] = None) -> None:
        for r in rovers or list(self.addrs):
            try:
                self.sock.sendto(json.dumps(d).encode(), self.addrs[r])
            except OSError:
                pass

    def estop(self, rovers: Optional[List[str]] = None) -> float:
        t = time.monotonic()
        for _ in range(8):                                    # identical to p4_estop_gui.py: 8 bursts, 5 ms apart
            self.send(dict(type="ESTOP", target="ALL", ts_ns=time.monotonic_ns()), rovers)
            time.sleep(0.005)
        return t

    def start(self, run_id: str, rovers: List[str], tries: int = 3) -> bool:
        with self._lock:
            self.acks = [a for a in self.acks if a.get("type") != "START_ACK"]
        for _ in range(tries):
            self.send(dict(type="START", target="ALL", run_id=run_id, status_port=self.cfg["status_port"]), rovers)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 0.5:
                with self._lock:
                    got = {a.get("rover") for a in self.acks if a.get("type") == "START_ACK"}
                if set(rovers) <= got:
                    return True
                time.sleep(0.02)
        return False

    def wait_ack(self, typ: str, rover: str, t_after: float, timeout: float = 1.0) -> Optional[dict]:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self._lock:
                for a in self.acks:
                    if a.get("type") == typ and a.get("rover") == rover and a["t_rx"] >= t_after:
                        return a
            time.sleep(0.01)
        return None

    def line(self, rovers: List[str]) -> str:
        out = []
        for r in rovers:
            s = self.status.get(r)
            if not s or time.monotonic() - self.seen.get(r, 0) > 2.0:
                out.append(f"{r}: -")
                continue
            gap = s.get("gap")
            age = s.get("pred_age")
            out.append(f"{r}: {s.get('phase', '')[:5]} {s.get('state', '')[:5]} {s.get('mode') or ''} "
                       f"v={s.get('v')} gap={gap if gap != '' else '-'} age={age if age != '' else '-'} "
                       f"{(s.get('reason') or '')[:24]}")
        return " | ".join(out)

    def close(self) -> None:
        self._run = False
        self.sock.close()


# ----------------------------------------------------------------------------------------------------- SSH
def ssh_user(cfg: dict, rover: str) -> str:
    return (cfg.get("ssh_users") or {}).get(rover, cfg["ssh_user"])


def rover_python(cfg: dict, rover: str) -> str:
    return (cfg.get("pythons") or {}).get(rover, cfg["python"])


def ssh_base(cfg: dict, rover: str) -> List[str]:
    return ["ssh"] + list(cfg["ssh_opts"]) + [f"{ssh_user(cfg, rover)}@{cfg['rovers'][rover]}"]


def remote_py(cfg: dict, args: List[str], rover: Optional[str] = None) -> str:
    py = rover_python(cfg, rover) if rover else cfg["python"]
    return f"cd {cfg['remote_dir']} && {py} -u " + " ".join(shlex.quote(str(a)) for a in args)


class RoverProc:
    """One remote command over SSH, stdout copied to a local file and scanned for READY / SUMMARY / ... lines."""

    def __init__(self, cfg: dict, rover: str, args: List[str], logfile: str, echo: bool = False) -> None:
        self.rover = rover
        self.lines: List[str] = []
        self.ready = threading.Event()
        self.summary: Optional[dict] = None
        self.tagged: Dict[str, dict] = {}
        self.echo = echo
        self._fh = open(logfile, "a", encoding="utf-8")
        self.p = subprocess.Popen(ssh_base(cfg, rover) + [remote_py(cfg, args, rover)], stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True, bufsize=1)
        self._th = threading.Thread(target=self._read, daemon=True)
        self._th.start()

    def _read(self) -> None:
        for line in self.p.stdout:
            line = line.rstrip("\n")
            self.lines.append(line)
            self._fh.write(line + "\n")
            self._fh.flush()
            if self.echo:
                print(f"  {self.rover}| {line}", flush=True)
            if line.startswith("READY "):
                self.ready.set()
            for tag in ("SUMMARY", "PREFLIGHT", "PROBE", "LIDAR", "COMPUTE", "FIT"):
                if line.startswith(tag + " "):
                    try:
                        self.tagged[tag] = json.loads(line[len(tag) + 1:])
                        if tag == "SUMMARY":
                            self.summary = self.tagged[tag]
                    except ValueError:
                        pass
        self.ready.set()
        self._fh.close()

    def alive(self) -> bool:
        return self.p.poll() is None

    def wait(self, timeout: Optional[float] = None) -> Optional[int]:
        try:
            return self.p.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            return None

    def tail(self, n: int = 12) -> str:
        return "\n".join(self.lines[-n:])


def fetch(cfg: dict, rover: str, pattern: str, dest: str) -> bool:
    src = f"{ssh_user(cfg, rover)}@{cfg['rovers'][rover]}:{cfg['remote_dir']}/logs/{pattern}"
    r = subprocess.run(["scp", "-q"] + list(cfg["ssh_opts"]) + [src, dest], capture_output=True, text=True)
    return r.returncode == 0


def parse_seeds(s: Optional[str]) -> Optional[List[int]]:
    if not s:
        return None
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


# ----------------------------------------------------------------------------------------------------- one run
def run_one(cfg: dict, op: Operator, run: CP.Run, yes: bool = False, extra: Optional[List[str]] = None,
            echo: bool = False) -> dict:
    logs = cfg["logs_dir"]
    print("\n" + "=" * 100)
    print(f"RUN {run.run_id}   rovers {','.join(run.rovers)}   stage {run.stage} {run.cond}")
    if run.note:
        print(f"SETUP: {run.note}")
    if not yes:
        ans = input("Enter = start, s = skip, q = quit > ").strip().lower()
        if ans == "s":
            return dict(run_id=run.run_id, skipped=True)
        if ans == "q":
            raise KeyboardInterrupt("quit")
    kept = archive_local_attempt(logs, run.run_id)
    if kept:
        print(f"earlier attempt of {run.run_id} kept in {os.path.dirname(kept[0])}")
    op.hb_targets = None
    op.hb_on = True
    procs: Dict[str, RoverProc] = {}
    out_log = os.path.join(logs, f"{run.run_id}_console.txt")
    for r in run.rovers:
        args = ["rover_main.py", "--rover", r] + run.argv(r) + list(extra or [])
        procs[r] = RoverProc(cfg, r, args, out_log, echo=echo)
        time.sleep(0.4)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 75 and not all(p.ready.is_set() for p in procs.values()):
        time.sleep(0.1)
    failed = [r for r, p in procs.items() if not p.alive() and p.summary and p.summary.get("outcome") != "DONE"]
    not_ready = [r for r, p in procs.items() if not p.ready.is_set() or not p.alive()]
    result = dict(run_id=run.run_id, started=False)
    if failed or not_ready:
        print(f"NOT READY: {not_ready or failed} - aborting this run")
        for r, p in procs.items():
            print(f"--- {r} ---\n{p.tail()}")
        op.estop([r for r, p in procs.items() if p.alive()])
    else:
        ok = op.start(run.run_id, run.rovers)
        result["started"] = ok
        if not ok:
            print("no START_ACK from every rover - E-stop")
            op.estop(run.rovers)
        t_start = time.monotonic()
        fired = set()
        last_print = 0.0
        try:
            while any(p.alive() for p in procs.values()):
                el = time.monotonic() - t_start
                if "estop_at" in run.operator and el >= run.operator["estop_at"] and "estop" not in fired:
                    fired.add("estop")
                    t_e = op.estop(run.rovers)
                    result["estop_sent_s"] = round(el, 3)
                    result["estop_ack_ms"] = {}
                    for r in run.rovers:
                        a = op.wait_ack("ESTOP_ACK", r, t_e, timeout=1.0)
                        result["estop_ack_ms"][r] = (dict(rtt_ms=round(1000 * (a["t_rx"] - t_e), 2),
                                                          rover_rx_to_zero_ms=a.get("rx_to_zero_ms")) if a else None)
                    print(f"E-STOP sent at {el:.2f} s, acks {result['estop_ack_ms']}")
                if "hb_stop_at" in run.operator and el >= run.operator["hb_stop_at"] and "hb" not in fired:
                    fired.add("hb")
                    op.hb_on = False
                    result["hb_stopped_s"] = round(el, 3)
                    print(f"heartbeat stopped at {el:.2f} s (operator-link-loss test)")
                if "stop_at" in run.operator and el >= run.operator["stop_at"] and "stop" not in fired:
                    fired.add("stop")
                    op.send(dict(type="STOP", target="ALL"), run.rovers)
                if el > 240:
                    print("run longer than 240 s - E-stop")
                    op.estop(run.rovers)
                    t_start = time.monotonic() - 200
                if time.monotonic() - last_print > 1.0:
                    last_print = time.monotonic()
                    print(f"{el:6.1f}s  {op.line(run.rovers)}", flush=True)
                time.sleep(0.05)
        except KeyboardInterrupt:
            print("\nCtrl+C -> E-STOP ALL")
            op.estop()
            for p in procs.values():
                p.wait(timeout=8)
            op.hb_on = True
            result["operator_abort"] = True
    for p in procs.values():
        p.wait(timeout=10)
    op.hb_on = True
    summaries = {r: p.summary for r, p in procs.items()}
    for r in run.rovers:
        if not fetch(cfg, r, f"{run.run_id}_{r}*", logs):
            print(f"WARNING: could not copy the {r} logs of {run.run_id} - they stay on the rover; "
                  f"run 'orchestrator.py pull-all' later")
    print(f"saved: {raw_files_line(logs, run.run_id, run.rovers)}")
    problems = run.check(summaries)
    result.update(summaries={r: dict(outcome=(s or {}).get("outcome"), reason=(s or {}).get("reason"),
                                     min_gap=(s or {}).get("min_lidar_gap_m"), dist=(s or {}).get("distance_m"),
                                     battery=(s or {}).get("battery_end_v")) for r, s in summaries.items()},
                  problems=problems)
    verdict = "AS EXPECTED" if not problems else "CHECK: " + "; ".join(problems)
    print(f"RESULT {run.run_id}: {verdict}")
    for r, s in result["summaries"].items():
        print(f"   {r}: {s['outcome']} {str(s['reason'])[:50]:50s} min gap {s['min_gap']}  dist {s['dist']}  "
              f"battery {s['battery']} V")
    _session_row(cfg, run, result)
    return result


def _run_file_re(run_id: str) -> "re.Pattern":
    return re.compile(rf"^{re.escape(run_id)}_(R[1-9](_|\.)|console\.txt$)")


def archive_local_attempt(logs: str, run_id: str) -> List[str]:
    """Files of an earlier attempt with this run id go to lab_logs/_prev/ - nothing is ever overwritten."""
    if not os.path.isdir(logs):
        return []
    rx = _run_file_re(run_id)
    names = [f for f in os.listdir(logs) if rx.match(f) and os.path.isfile(os.path.join(logs, f))]
    return RL.archive_files(logs, names, run_id)


def raw_files_line(logs: str, run_id: str, rovers: List[str]) -> str:
    parts = []
    for r in rovers:
        files = [f for f in os.listdir(logs) if f.startswith(f"{run_id}_{r}")] if os.path.isdir(logs) else []
        kb = sum(os.path.getsize(os.path.join(logs, f)) for f in files) / 1e3
        kinds = [k for k in ("csv", "meta", "summary", "esp32", "lidar") if any(k in f for f in files)]
        parts.append(f"{r} {len(files)} files {kb:.0f} kB [{' '.join(kinds) or 'NONE'}]")
    return "; ".join(parts)


def _session_row(cfg: dict, run: CP.Run, res: dict) -> None:
    p = os.path.join(cfg["logs_dir"], f"session_{datetime.date.today().isoformat()}.csv")
    new = not os.path.exists(p)
    with open(p, "a", newline="") as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(["time", "run_id", "stage", "cond", "rovers", "outcomes", "min_gaps", "batteries", "problems"])
        s = res.get("summaries", {})
        w.writerow([datetime.datetime.now().strftime("%H:%M:%S"), run.run_id, run.stage, run.cond,
                    ",".join(run.rovers), json.dumps({r: v["outcome"] for r, v in s.items()}),
                    json.dumps({r: v["min_gap"] for r, v in s.items()}),
                    json.dumps({r: v["battery"] for r, v in s.items()}), "; ".join(res.get("problems", []))])


# ----------------------------------------------------------------------------------------------------- commands
def cmd_check_ssh(cfg, a) -> int:
    bad = 0
    for r in C.ORDER:
        py = rover_python(cfg, r)
        p = subprocess.run(ssh_base(cfg, r) + [f"cd {cfg['remote_dir']} 2>/dev/null; {py} --version; "
                                               f"hostname; test -f ~/{cfg['remote_dir']}/rover_main.py && echo kit-ok "
                                               f"|| echo kit-missing"], capture_output=True, text=True, timeout=20)
        ok = p.returncode == 0
        bad += not ok
        print(f"[{'PASS' if ok else 'FAIL'}] {r} {ssh_user(cfg, r)}@{cfg['rovers'][r]}: {(p.stdout + p.stderr).strip()}")
    return 1 if bad else 0


def _kit_tar() -> bytes:
    buf = io.BytesIO()
    skip = {"logs", "lab_logs", "lab_results", "__pycache__", ".git", "sil_logs"}   # 2026-12-07: + lab_results

    def filt(ti):
        parts = set(ti.name.replace("\\", "/").split("/"))
        if parts & skip or ti.name.endswith((".pyc", ".zip")) or "/sil/logs" in ti.name.replace("\\", "/"):
            return None
        return ti
    with tarfile.open(fileobj=buf, mode="w:gz") as tf:
        for name in sorted(os.listdir(KIT)):
            tf.add(os.path.join(KIT, name), arcname=name, filter=filt)
    return buf.getvalue()


def cmd_deploy(cfg, a) -> int:
    data = _kit_tar()
    tmp = os.path.join(cfg["logs_dir"], "platoonx_kit.tgz")
    with open(tmp, "wb") as fh:
        fh.write(data)
    print(f"kit archive {len(data) / 1e3:.0f} kB")
    bad = 0
    for r in (a.rovers.split(",") if a.rovers else C.ORDER):
        py = rover_python(cfg, r)
        dst = f"{ssh_user(cfg, r)}@{cfg['rovers'][r]}:/tmp/platoonx_kit.tgz"
        p1 = subprocess.run(["scp", "-q"] + list(cfg["ssh_opts"]) + [tmp, dst], capture_output=True, text=True)
        cmd = (f"mkdir -p {cfg['remote_dir']}/logs && tar -xzf /tmp/platoonx_kit.tgz -C {cfg['remote_dir']} && "
               f"({py} -c 'import serial' 2>/dev/null || {py} -m pip install pyserial "
               f"|| {py} -m pip install --user pyserial) "                 # venv first: --user fails inside one
               f"&& cd {cfg['remote_dir']} && {py} tests/test_lab_units.py | tail -1")
        p2 = subprocess.run(ssh_base(cfg, r) + [cmd], capture_output=True, text=True, timeout=300)
        ok = p1.returncode == 0 and p2.returncode == 0
        bad += not ok
        print(f"[{'PASS' if ok else 'FAIL'}] deploy {r}: {(p1.stderr + p2.stdout + p2.stderr).strip()[-300:]}")
    return 1 if bad else 0


def cmd_push_calib(cfg, a) -> int:
    bad = 0
    for r in C.ORDER:
        dst = f"{ssh_user(cfg, r)}@{cfg['rovers'][r]}:{cfg['remote_dir']}/rover_lab/rover_calib.json"
        p = subprocess.run(["scp", "-q"] + list(cfg["ssh_opts"]) + [C.CALIB_FILE, dst], capture_output=True, text=True)
        bad += p.returncode != 0
        print(f"[{'PASS' if p.returncode == 0 else 'FAIL'}] calibration -> {r} {p.stderr.strip()}")
    return 1 if bad else 0


def _parallel(cfg, rovers, args_of, tag, timeout=600) -> Dict[str, RoverProc]:
    procs = {r: RoverProc(cfg, r, args_of(r), os.path.join(cfg["logs_dir"], f"{tag}_console.txt")) for r in rovers}
    for p in procs.values():
        p.wait(timeout=timeout)
        p._th.join(timeout=2)
    return procs


def cmd_preflight(cfg, a) -> int:
    rovers = a.rovers.split(",") if a.rovers else list(C.ORDER)
    extra = ["--with-tests"] if a.with_tests else []
    procs = _parallel(cfg, rovers, lambda r: ["hw_tests/preflight.py", "--rover", r] + extra,
                      f"preflight_{datetime.date.today().isoformat()}")
    bad = 0
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    for r, p in procs.items():
        res = p.tagged.get("PREFLIGHT")
        with open(os.path.join(cfg["logs_dir"], f"preflight_{r}_{stamp}.json"), "w") as fh:
            json.dump(dict(rover=r, time=stamp, result=res, lines=p.lines), fh, indent=1, default=str)
        print(f"\n===== {r} =====")
        print("\n".join(line for line in p.lines if line.startswith("[")))
        bad += not (res and res.get("ok"))
    print(f"\npreflight: {len(rovers) - bad}/{len(rovers)} rovers without FAIL")
    return 1 if bad else 0


def cmd_probe(cfg, a) -> int:
    rid = a.run_id
    procs = {}
    for r in C.ORDER:                                         # R1 first: its time server must run for the sync
        procs[r] = RoverProc(cfg, r, ["hw_tests/link_probe.py", "--rover", r, "--run-id", rid, "--duration",
                                      str(a.duration)], os.path.join(cfg["logs_dir"], f"{rid}_console.txt"))
        time.sleep(0.5)
    for p in procs.values():
        p.wait(timeout=a.duration + 120)
        p._th.join(timeout=2)
    for r in C.ORDER:
        fetch(cfg, r, f"{rid}_{r}*", cfg["logs_dir"])
        res = procs[r].tagged.get("PROBE") or {}
        print(f"\n== {r} (clock {res.get('clock', {}).get('mode')}, wifi {(res.get('wifi') or [{}])[0]})")
        for link, s in (res.get("links") or {}).items():
            ow = s.get("one_way_ms") or {}
            rtt = s.get("rtt_ms") or {}
            print(f"   {link}: received {s.get('received')}, loss {s.get('loss_pct')} %, one-way p50/p95/max "
                  f"{_f(ow.get('p50'))}/{_f(ow.get('p95'))}/{_f(ow.get('max'))} ms, RTT p50 {_f(rtt.get('p50'))} ms, "
                  f"outages>0.5s {s.get('outages_over_0p5s')} (max {s.get('outage_max_s')} s)")
    print(f"\nlogs in {cfg['logs_dir']}; also: python rover_evidence.py comm {cfg['logs_dir']}/{rid}_R2.csv")
    return 0


def _f(x):
    return "-" if x is None else f"{x:.1f}"


def cmd_lidarcal(cfg, a) -> int:
    sys.path.insert(0, os.path.join(KIT, "hw_tests"))
    import lidar_probe as LP
    r = a.rover
    pairs = []
    for d in [float(x) for x in a.distances.split(",")]:
        input(f"\n[{r}] put the target face at {d:.2f} m from the FRONT BUMPER (tape), square to the rover. Enter > ")
        p = RoverProc(cfg, r, ["hw_tests/lidar_probe.py", "--rover", r, "--seconds", str(a.seconds)],
                      os.path.join(cfg["logs_dir"], f"t4b_{r}_console.txt"))
        p.wait(timeout=30)
        p._th.join(timeout=2)
        s = p.tagged.get("LIDAR") or {}
        print(f"   sensor median {s.get('median_m')} m, sd {s.get('sd_mm')} mm, valid {s.get('valid_pct')} %")
        if s.get("median_m") is not None:
            pairs.append((d, s["median_m"]))
    if len(pairs) < 3:
        print("need >= 3 valid points")
        return 1
    f = LP.fit(pairs)
    print("FIT " + json.dumps(f))
    with open(os.path.join(cfg["logs_dir"], f"t4b_{r}_{datetime.date.today().isoformat()}.json"), "w") as fh:
        json.dump(f, fh, indent=1)
    if a.write:
        C.save_calibration(r, dict(lidar_offset_m=f["offset_m"], lidar_scale=f["scale"]),
                           note=f"T4b {datetime.datetime.now():%Y-%m-%d %H:%M}: offset {f['offset_m']} m, scale "
                                f"{f['scale']}, max residual {f['max_resid_mm']} mm")
        print(f"rover_calib.json updated for {r}; now: python laptop/orchestrator.py push-calib")
    return 0


def cmd_pull_all(cfg, a) -> int:
    """Back up the rovers' whole log folders (every run, also aborted ones) to lab_logs/rover_backup/<R>/."""
    bad = 0
    for r in (a.rovers.split(",") if a.rovers else C.ORDER):
        dest = os.path.join(cfg["logs_dir"], "rover_backup", r)
        os.makedirs(dest, exist_ok=True)
        src = f"{ssh_user(cfg, r)}@{cfg['rovers'][r]}:{cfg['remote_dir']}/logs/."
        p = subprocess.run(["scp", "-q", "-r", "-p"] + list(cfg["ssh_opts"]) + [src, dest],
                           capture_output=True, text=True)
        n = sum(len(fs) for _, _, fs in os.walk(dest))
        bad += p.returncode != 0
        print(f"[{'PASS' if p.returncode == 0 else 'FAIL'}] {r} -> {dest} ({n} files) {p.stderr.strip()[-200:]}")
    return 1 if bad else 0


class _Tee:
    """Copy everything the orchestrator prints to lab_logs/orchestrator_<date>.txt."""

    def __init__(self, stream, path: str) -> None:
        self.stream = stream
        self.fh = open(path, "a", encoding="utf-8")

    def write(self, s: str) -> int:
        self.stream.write(s)
        try:
            self.fh.write(s)
            if "\n" in s:
                self.fh.flush()
        except (OSError, ValueError):
            pass
        return len(s)

    def flush(self) -> None:
        self.stream.flush()
        try:
            self.fh.flush()
        except (OSError, ValueError):
            pass

    def __getattr__(self, name):
        return getattr(self.stream, name)


def start_transcript(logs: str, argv: List[str]) -> None:
    os.makedirs(logs, exist_ok=True)
    tee = _Tee(sys.stdout, os.path.join(logs, f"orchestrator_{datetime.date.today().isoformat()}.txt"))
    tee.fh.write(f"\n##### {datetime.datetime.now():%Y-%m-%d %H:%M:%S}  orchestrator {' '.join(argv)}\n")
    sys.stdout = tee


def cmd_estop(cfg, a) -> int:
    op = Operator(cfg)
    t = op.estop()
    time.sleep(0.5)
    acks = [x for x in op.acks if x.get("type") == "ESTOP_ACK" and x["t_rx"] >= t]
    print(f"E-STOP sent to {list(cfg['rovers'])}; acknowledged by {sorted({x['rover'] for x in acks})}")
    op.close()
    return 0


def cmd_plans(cfg, a) -> int:
    print(CP.describe())
    return 0


def cmd_plan(cfg, a) -> int:
    rovers = a.rovers.split(",") if a.rovers else list(C.ORDER)
    runs = CP.plan(a.name, seeds=parse_seeds(a.seeds), rovers=rovers, distance=a.distance or cfg.get("distance"))
    if a.only:
        runs = [r for r in runs if a.only in r.run_id]
    if a.start_from:
        ids = [r.run_id for r in runs]
        if a.start_from not in ids:
            print(f"{a.start_from} not in the plan")
            return 1
        runs = runs[ids.index(a.start_from):]
    print(f"plan {a.name}: {len(runs)} runs")
    if a.dry:
        for r in runs:
            for n in r.rovers:
                print(f"  {r.run_id} {n}: rover_main.py --rover {n} " + " ".join(r.argv(n)))
        return 0
    op = Operator(cfg)
    results = []
    try:
        for r in runs:
            res = run_one(cfg, op, r, yes=a.yes, echo=a.echo)
            results.append(res)
            if res.get("problems") and not a.keep_going:
                if input("problems in this run - continue the plan? [y/N] > ").strip().lower() != "y":
                    break
    except KeyboardInterrupt:
        print("\nplan stopped")
        op.estop()
    finally:
        op.close()
    done = [r for r in results if r.get("started")]
    print(f"\n{len(done)} runs done, {sum(bool(r.get('problems')) for r in done)} with problems. "
          f"Analyse: python laptop/analyze_runs.py runs --stage {runs[0].stage if runs else ''}")
    return 0


def cmd_run(cfg, a) -> int:
    rovers = a.rovers.split(",")
    run = CP.Run(run_id=a.run_id, rovers=rovers, common=shlex.split(a.args), stage=a.stage or "adhoc")
    op = Operator(cfg)
    try:
        run_one(cfg, op, run, yes=a.yes, echo=True)
    finally:
        op.close()
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="PLATOON-X lab orchestrator")
    sp = ap.add_subparsers(dest="cmd", required=True)
    sp.add_parser("check-ssh")
    p = sp.add_parser("deploy")
    p.add_argument("--rovers", default=None)
    sp.add_parser("push-calib")
    p = sp.add_parser("preflight")
    p.add_argument("--rovers", default=None)
    p.add_argument("--with-tests", action="store_true")
    sp.add_parser("plans")
    p = sp.add_parser("plan")
    p.add_argument("name")
    p.add_argument("--seeds", default=None, help="e.g. 1-5 or 1,3")
    p.add_argument("--rovers", default=None, help="single-rover plans: which rovers (default all)")
    p.add_argument("--distance", type=float, default=None, help="leader travel (m)")
    p.add_argument("--only", default=None, help="only runs whose id contains this")
    p.add_argument("--from", dest="start_from", default=None, help="resume from this run id")
    p.add_argument("--yes", action="store_true", help="no prompt before each run (rovers must be re-placed!)")
    p.add_argument("--keep-going", action="store_true")
    p.add_argument("--dry", action="store_true", help="print the rover command lines only")
    p.add_argument("--echo", action="store_true", help="show the rovers' console output")
    p = sp.add_parser("run")
    p.add_argument("--run-id", required=True)
    p.add_argument("--rovers", default="R1,R2,R3")
    p.add_argument("--args", default="", help="rover_main arguments (quoted)")
    p.add_argument("--stage", default="")
    p.add_argument("--yes", action="store_true")
    p = sp.add_parser("probe")
    p.add_argument("--run-id", default=f"t3_native_{datetime.datetime.now():%m%d_%H%M}")
    p.add_argument("--duration", type=float, default=60.0)
    p = sp.add_parser("lidarcal")
    p.add_argument("--rover", required=True, choices=list(C.ORDER))
    p.add_argument("--distances", default="0.4,0.6,0.8,1.0,1.5,2.0")
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--write", action="store_true")
    sp.add_parser("estop")
    p = sp.add_parser("pull-all", help="back up every rover's whole log folder to lab_logs/rover_backup/")
    p.add_argument("--rovers", default=None)
    a = ap.parse_args(argv)
    cfg = load_cfg()
    if a.cmd not in ("plans",):
        start_transcript(cfg["logs_dir"], sys.argv[1:] if argv is None else list(argv))
    fn = {"check-ssh": cmd_check_ssh, "deploy": cmd_deploy, "push-calib": cmd_push_calib, "preflight": cmd_preflight,
          "plans": cmd_plans, "plan": cmd_plan, "run": cmd_run, "probe": cmd_probe, "lidarcal": cmd_lidarcal,
          "estop": cmd_estop, "pull-all": cmd_pull_all}[a.cmd]
    return fn(cfg, a)


if __name__ == "__main__":
    sys.exit(main())
