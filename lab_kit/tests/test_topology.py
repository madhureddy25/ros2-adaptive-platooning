#!/usr/bin/env python3
"""
test_topology.py - unit checks of rover_lab/topology.py (Group C leader election), no network, no threads.

    python tests/test_topology.py
"""
from __future__ import annotations

import os
import socket
import sys
import time

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

import platoonx_ctrl as P  # noqa: E402
from rover_lab.topology import Announcement, ElectionAgent, ElectionConfig, promoted_lane_end  # noqa: E402

RES = []


def check(name, ok, detail=""):
    RES.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


def ages(**kw):
    """ages(r0=0.05, r1=0.4) -> rx_age callable by id."""
    d = {int(k[1:]): v for k, v in kw.items()}
    return lambda i: d.get(i, 0.05)


def main() -> int:
    cfg = ElectionConfig()
    check("0  3 missed beats at 10 Hz + 50 ms allowance = 0.35 s", abs(cfg.lost_after - 0.35) < 1e-9,
          f"({cfg.lost_after})")

    a = ElectionAgent(1, [0, 1, 2])
    d = a.update(ages(r0=0.12), {})
    check("1  nominal: leader heard 0.12 s ago -> no election", d.event == "NONE" and a.leader_id == 0)

    a = ElectionAgent(1, [0, 1, 2])
    d1 = a.update(ages(r0=0.35), {})
    d2 = a.update(ages(r0=0.351), {})
    check("2  boundary: 0.35 s -> NONE, 0.351 s -> PROMOTE (R2, epoch 1)",
          d1.event == "NONE" and d2.event == "PROMOTE" and a.leader_id == 1 and a.epoch == 1 and a.is_leader,
          f"({d1.event}, {d2.event}, epoch {a.epoch}, missed {d2.detail.get('missed')})")

    b = ElectionAgent(2, [0, 1, 2])
    d1 = b.update(ages(r0=0.40, r1=0.05), {})
    d2 = b.update(ages(r0=0.50, r1=0.05), {1: Announcement(1, 1)})
    check("3  R3: R1 lost, R2 alive -> RETARGET to R2 at once, then ADOPT epoch 1 from R2's packet",
          d1.event == "RETARGET" and d1.leader_id == 1 and d2.event == "ADOPT" and b.epoch == 1 and not b.is_leader,
          f"({d1.event}->{d2.event}, leader R{b.leader_id + 1}, epoch {b.epoch})")

    d3 = b.update(ages(r0=9.0, r1=0.40), {1: Announcement(1, 1)})
    check("4  cascade: R3 after the first election, R2 lost too -> R3 PROMOTE, epoch 2",
          d3.event == "PROMOTE" and b.leader_id == 2 and b.epoch == 2, f"({d3.event}, epoch {b.epoch})")

    c = ElectionAgent(1, [0, 1, 2])
    flaps = [c.update(ages(r0=0.30), {}).event for _ in range(6)]
    real = c.update(ages(r0=0.45), {}).event
    back = c.update(ages(r0=0.02), {0: Announcement(0, 0)}).event
    check("5  flapping: six 0.30 s gaps -> 0 elections; real loss -> 1; old leader back -> still R2 (sticky)",
          flaps == ["NONE"] * 6 and real == "PROMOTE" and back == "NONE" and c.leader_id == 1,
          f"(flaps {set(flaps)}, real {real}, back {back})")

    e = ElectionAgent(1, [0, 1, 2])
    r1 = e.update(ages(r0=0.5), {}, lidar_ok=False).event
    r2 = e.update(ages(r0=0.6), {}, lidar_ok=False).event
    r3 = e.update(ages(r0=0.55), {}, lidar_ok=True).event
    check("6  no LiDAR -> PROMOTE_REFUSED (logged once), stays follower; LiDAR back -> PROMOTE",
          (r1, r2, r3) == ("PROMOTE_REFUSED", "NONE", "PROMOTE"), f"({r1}, {r2}, {r3})")

    f = ElectionAgent(0, [0, 1, 2])
    d = f.update(ages(r1=0.05, r2=0.05), {1: Announcement(1, 1)})
    check("7  old leader R1 hears epoch 1 led by R2 -> DEPOSED (keeps its old epoch)",
          d.event == "DEPOSED" and f.deposed and f.epoch == 0, f"({d.event})")

    g = ElectionAgent(2, [0, 1, 2])
    d = g.update(ages(r0=0.05, r1=0.70), {})
    check("8  R3: R2 (not the leader) lost while R1 alive -> no retarget past a rover that may still be there",
          d.event == "NONE" and g.leader_id == 0 and 1 in g.lost, f"({d.event}, lost {sorted(g.lost)})")

    h1, h2 = ElectionAgent(1, [0, 1, 2]), ElectionAgent(1, [0, 1, 2])
    seq = [0.1, 0.2, 0.3, 0.36, 0.5]
    same = [h1.update(ages(r0=x), {}) for x in seq] == [h2.update(ages(r0=x), {}) for x in seq]
    check("9  deterministic: same inputs -> same decisions", same)

    check("10 promoted lane end: R2 at 3.0 - 0.9 = 2.1 m, R3 at 1.2 m",
          abs(promoted_lane_end(3.0, 1, 0.9) - 2.1) < 1e-9 and abs(promoted_lane_end(3.0, 2, 0.9) - 1.2) < 1e-9)

    # 11: the V2V link drops packets of an older epoch once the receiver has adopted a newer one
    port = 15991
    rx = P.V2VLink(2, port, bind_ip="127.0.0.1")
    tx = P.V2VLink(0, port + 1, bind_ip="127.0.0.1", downstream=[("127.0.0.1", port)])
    try:
        rx.epoch = 1
        tx.epoch = 0
        tx.send_state(P.V2VMessage(0, 5, time.monotonic(), 1.0, 0.2, 0.0), extra=dict(st="RUN", ldr=0))
        time.sleep(0.05)
        rx.poll(time.monotonic())
        dropped = rx.stats["old_epoch"] == 1 and rx.latest(0) is None
        tx.epoch = 1
        tx.send_state(P.V2VMessage(0, 6, time.monotonic(), 1.0, 0.2, 0.0), extra=dict(st="RUN", ldr=1))
        time.sleep(0.05)
        rx.poll(time.monotonic())
        kept = rx.latest(0) is not None and rx.latest_extra(0).get("ldr") == 1
    finally:
        rx.close()
        tx.close()
    check("11 V2VLink: epoch-0 packet dropped after adopting epoch 1; epoch-1 packet kept with its 'ldr'",
          dropped and kept, f"(old_epoch {rx.stats['old_epoch']})")

    n_fail = RES.count(False)
    print(f"\n{len(RES)} checks, {n_fail} FAIL")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
