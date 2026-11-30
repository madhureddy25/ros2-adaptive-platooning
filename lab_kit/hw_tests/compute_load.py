#!/usr/bin/env python3
"""
compute_load.py - T9: how long one control step of every strategy takes on THIS computer (run it on a Pi, no motion).

The 10 Hz loop has 100 ms per cycle and the safety layer latches STOP on a period above 250 ms (P4). The heaviest law
is DMPC (61 candidate accelerations x 8-step rollouts per cycle). Each strategy runs 1000 steps of a realistic
follower situation (ROVER_V3, all layers on, a predecessor 1 m ahead with a speed wobble, LiDAR valid).

    python3 hw_tests/compute_load.py            # table + COMPUTE {json}; PASS if every p99 < 50 ms
The runs themselves also log the real loop time of every cycle (loop_ms) - analyze_runs.py reports its p99.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

import platoonx_ctrl as P  # noqa: E402


def bench(strategy: str, n: int = 1000) -> dict:
    ctrl = P.FollowerController(P.ROVER_V3, strategy)
    times = []
    x_p, v_p, x, v = 1.0, 0.22, 0.0, 0.22
    for k in range(n):
        t = 1000.0 + 0.1 * k
        v_p = 0.22 + 0.05 * math.sin(0.3 * t)
        x_p += v_p * 0.1
        pm = P.V2VMessage(0, k, t - 0.03, x_p, v_p, 0.015 * math.cos(0.3 * t))
        ego = P.EgoState(x, v, 0.0)
        t0 = time.perf_counter()
        out = ctrl.step(t, 0.1, ego, pm, pm, x_p - x, True, True)
        times.append(1000 * (time.perf_counter() - t0))
        v = max(0.0, v + out.a_des * 0.1)
        x += v * 0.1
    times.sort()
    return dict(strategy=strategy, p50_ms=round(times[len(times) // 2], 3),
                p99_ms=round(times[int(0.99 * (len(times) - 1))], 3), max_ms=round(times[-1], 3))


def main() -> int:
    rows = [bench(s) for s in P.STRATEGIES_V3]
    t0 = time.perf_counter()
    for _ in range(1000):
        json.dumps(dict(type="STATE", sender_id=1, sequence_number=1, sim_time=1.0, x=1.0, velocity=0.2,
                        acceleration=0.0, epoch=0, relay=False, st="RUN"))
    enc = 1000 * (time.perf_counter() - t0) / 1000
    ok = all(r["p99_ms"] < 50.0 for r in rows)
    print(f"{'strategy':10s} {'p50 ms':>8s} {'p99 ms':>8s} {'max ms':>8s}")
    for r in rows:
        print(f"{r['strategy']:10s} {r['p50_ms']:8.3f} {r['p99_ms']:8.3f} {r['max_ms']:8.3f}")
    print(f"JSON encode of a V2V packet: {enc:.4f} ms")
    print(f"[{'PASS' if ok else 'FAIL'}] every strategy p99 < 50 ms (half the 100 ms cycle; overrun STOP at 250 ms)")
    print("COMPUTE " + json.dumps(dict(ok=ok, strategies=rows, json_encode_ms=round(enc, 4))))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
