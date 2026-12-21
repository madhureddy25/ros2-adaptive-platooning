#!/usr/bin/env python3
"""
sil_platoon.py - software-in-the-loop: the real rover runtime (RoverNode, safety, V2V over real UDP on localhost,
logging) for 1-3 rovers against simulated rover physics, ESP32 and LiDAR. Same command lines as on the Pis.

    python sil/sil_platoon.py --plan P5 --limit 2          # runs of a laptop/campaigns.py plan, then analysis
    python sil/sil_platoon.py --args "--profile dip --strategy sscacc" --run-id sil_dip
Logs go to sil/logs (or --log-dir). Followed by the same analysis as the lab: rover_evidence.py + analyze_runs.py.
"""
from __future__ import annotations

import argparse
import json
import os
import shlex
import socket
import sys
import threading
import time
from typing import Dict, List, Optional

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

import rover_main as RM  # noqa: E402
from rover_lab import config as C  # noqa: E402
from rover_lab.node import RoverNode  # noqa: E402
from rover_lab.sim import SimESP32, SimLidar, SimWorld  # noqa: E402

BASE_V2V, BASE_OP, TIME_PORT, STATUS_PORT = 15100, 15200, 15307, 15310


def sil_overrides() -> Dict[str, dict]:
    return {n: dict(ip="127.0.0.1", v2v_port=BASE_V2V + i, op_port=BASE_OP + i, time_port=TIME_PORT,
                    status_port=STATUS_PORT) for i, n in enumerate(C.ORDER)}


class SilOperator:
    """In-process stand-in for the laptop GUI: START, heartbeat, E-stop, STOP; collects status packets."""

    def __init__(self, ov: Dict[str, dict], rovers: List[str]) -> None:
        self.addrs = {n: ("127.0.0.1", ov[n]["op_port"]) for n in rovers}
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", STATUS_PORT))
        self.sock.settimeout(0.1)
        self.status: Dict[str, dict] = {}
        self.acks: List[dict] = []
        self.hb_on = False
        self._run = True
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._hb, daemon=True).start()

    def _rx(self) -> None:
        while self._run:
            try:
                data, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                d = json.loads(data.decode())
            except Exception:
                continue
            if d.get("type") == "STATUS":
                self.status[d.get("rover")] = d
            else:
                self.acks.append(dict(d, t_rx=time.monotonic()))

    def _hb(self) -> None:
        n = 0
        while self._run:
            if self.hb_on:
                n += 1
                self.send(dict(type="HB", seq=n, status_port=STATUS_PORT))
            time.sleep(0.2)

    def send(self, d: dict, rovers: Optional[List[str]] = None) -> None:
        for r in rovers or list(self.addrs):
            try:
                self.sock.sendto(json.dumps(d).encode(), self.addrs[r])
            except OSError:
                pass

    def close(self) -> None:
        self._run = False
        self.sock.close()


def run(argv_by_rover: Dict[str, List[str]], world: Optional[SimWorld] = None, heartbeat: bool = True,
        start_delay: float = 0.5, timeout: float = 120.0, estop_at: Optional[float] = None,
        hb_stop_at: Optional[float] = None, stop_at: Optional[float] = None, echo: bool = False,
        op_factory=None, actions=None, world_spec: Optional[dict] = None) -> dict:
    """argv_by_rover: {'R1': [...rover_main args...], 'R2': [...], ...}. Returns summaries + ground truth.
    op_factory(ov, rovers) -> operator object (default SilOperator; the tests pass the lab orchestrator's Operator).
    actions (2026-12-21, Group C): [(t_s, fn), ...] -> fn(world) once, t_s after START (e.g. lift a rover, 9A).
    world_spec (2026-12-21, Group C): {"names": order front to back, "gaps": clear gaps, "wall": what the leader sees
    ahead, m from its start (road events: the box)} when no world is given."""
    rovers = [n for n in C.ORDER if n in argv_by_rover]
    if world is None and world_spec:
        world = SimWorld(names=list(world_spec.get("names", rovers)), gaps=tuple(world_spec.get("gaps", (0.90, 0.90))),
                         wall=float(world_spec.get("wall", 6.0)))
    world = world or SimWorld(names=rovers)
    world.start()
    ov = sil_overrides()
    op = (op_factory or SilOperator)(ov, rovers)
    nodes, threads = {}, {}
    out_lines: List[str] = []

    def pr(*a, **kw):
        s = " ".join(str(x) for x in a)
        out_lines.append(s)
        if echo:
            print(s, flush=True)
    try:
        for n in rovers:
            a = RM.build_parser().parse_args(["--rover", n] + list(argv_by_rover[n]))
            spec = RM.spec_from_args(a)
            rcfg = C.load(n, calib_file=a.calib, overrides=ov[n])
            peers = {k: v for k, v in C.peers(n, ov).items() if k in rovers}
            node = RoverNode(spec, rcfg, SimESP32(world, n), SimLidar(world, n), peers, bind_ip="127.0.0.1",
                             print_fn=pr)
            nodes[n] = node
            threads[n] = threading.Thread(target=node.run, name=f"node-{n}", daemon=True)
            threads[n].start()
            time.sleep(0.2)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60 and not all(nd.ready_evt.is_set() for nd in nodes.values()):
            time.sleep(0.05)
        op.hb_on = heartbeat
        time.sleep(start_delay)
        for _ in range(3):
            op.send(dict(type="START", target="ALL", status_port=STATUS_PORT))
            time.sleep(0.02)
        t_start = time.monotonic()
        hb_stopped = estopped = stopped = False
        pending = sorted(actions or [], key=lambda a: a[0])
        while any(th.is_alive() for th in threads.values()) and time.monotonic() - t_start < timeout:
            el = time.monotonic() - t_start
            while pending and el >= pending[0][0]:
                pending.pop(0)[1](world)
            if estop_at is not None and el >= estop_at and not estopped:
                estopped = True
                for _ in range(8):                               # same 8x burst as p4_estop_gui.py
                    op.send(dict(type="ESTOP", target="ALL", ts_ns=time.monotonic_ns()))
                    time.sleep(0.005)
            if hb_stop_at is not None and el >= hb_stop_at and not hb_stopped:
                hb_stopped = True
                op.hb_on = False
            if stop_at is not None and el >= stop_at and not stopped:
                stopped = True
                op.send(dict(type="STOP", target="ALL"))
            time.sleep(0.05)
        for th in threads.values():
            th.join(timeout=5.0)
    finally:
        op.close()
        world.stop()
    return dict(summaries={n: nd.result for n, nd in nodes.items()},
                true_min_gap={k: round(v, 4) for k, v in world.min_gap.items()},
                acks=op.acks, status=dict(op.status), lines=out_lines,
                contact=any(v <= 0.0 for v in world.min_gap.values()))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="PLATOON-X software-in-the-loop")
    ap.add_argument("--plan", default=None, help="a plan of laptop/campaigns.py (P5, P6, ..., T5, T8, SMOKE)")
    ap.add_argument("--limit", type=int, default=None, help="only the first N runs of the plan")
    ap.add_argument("--args", default="", help="extra rover_main args for a single ad-hoc run (all rovers)")
    ap.add_argument("--run-id", default="sil_adhoc")
    ap.add_argument("--rovers", default="R1,R2,R3")
    ap.add_argument("--log-dir", default=os.path.join(KIT, "sil", "logs"))
    ap.add_argument("--echo", action="store_true")
    a = ap.parse_args(argv)
    sys.path.insert(0, os.path.join(KIT, "laptop"))
    import campaigns as CP  # noqa: E402
    if a.plan:
        runs = CP.plan(a.plan)
        if a.limit:
            runs = runs[: a.limit]
    else:
        runs = [CP.Run(run_id=a.run_id, rovers=a.rovers.split(","), common=shlex.split(a.args))]
    fails = 0
    for r in runs:
        argv_by = {n: r.argv(n, log_dir=a.log_dir, sil=True) for n in r.rovers}
        res = run(argv_by, echo=a.echo, **r.sil_kwargs())
        outs = {n: (s or {}).get("outcome") for n, s in res["summaries"].items()}
        mg = {n: (s or {}).get("min_lidar_gap_m") for n, s in res["summaries"].items() if n != "R1"}
        probs = r.check(res["summaries"], res["contact"])
        fails += bool(probs)
        print(f"[{'PASS' if not probs else 'FAIL'}] {r.run_id}: outcomes {outs}, min LiDAR gap {mg}, "
              f"true min gap {res['true_min_gap']}" + (f"  PROBLEMS: {probs}" if probs else ""), flush=True)
    print(f"\n{len(runs)} SIL runs, {fails} FAIL; logs in {a.log_dir}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
