#!/usr/bin/env python3
"""
link_probe.py - T3 / P5b native network baseline: V2V-like packets between the rovers, no motion.

Run on R1, R2 and R3 at the same time (the orchestrator does: `orchestrator.py probe --duration 60`):
    python3 hw_tests/link_probe.py --rover R2 --run-id t3_native --duration 60
Every rover sends a PROBE to every other rover at 10 Hz (same port and rate as the V2V state packets) and echoes the
probes it receives. Per link it measures: loss (sequence numbers), one-way age (needs the shared time base: chrony or
the software sync to R1, which runs its time server during the probe), round-trip time (no clock needed), jitter,
outages > 0.5 s, and the Wi-Fi link (AP, channel, signal) every 5 s.
Files: logs/<run-id>_<R>.csv (RunLogger columns, pred_* = from the predecessor, lead_* = from R1, so
`rover_evidence.py comm` works on it), logs/<run-id>_<R>_probe.json (all numbers). Last line: PROBE {json}.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import statistics
import sys
import threading
import time

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

import platoonx_ctrl as P  # noqa: E402
from rover_lab import config as C  # noqa: E402
from rover_lab.clock import TimeServer, choose_clock  # noqa: E402
from rover_lab.node import wifi_info  # noqa: E402


def pct(xs, q):
    xs = sorted(xs)
    if not xs:
        return None
    k = (len(xs) - 1) * q / 100.0
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def main(argv=None, overrides_by_rover=None, bind_ip="0.0.0.0") -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rover", required=True, choices=list(C.ORDER))
    ap.add_argument("--run-id", default="t3_native")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--clock", default="auto", choices=["auto", "wall", "ping", "arrival"])
    ap.add_argument("--log-dir", default=os.path.join(KIT, "logs"))
    a = ap.parse_args(argv)
    ob = overrides_by_rover or {}
    cfg = C.load(a.rover, overrides=ob.get(a.rover))
    peers = C.peers(a.rover, ob)
    me = cfg.id
    lead = cfg if a.rover == "R1" else peers["R1"]
    ts = TimeServer(cfg.time_port, bind_ip) if a.rover == "R1" else None
    clock = choose_clock(a.clock, a.rover == "R1", (lead.ip, lead.time_port), print)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((bind_ip, cfg.v2v_port))
    sock.settimeout(0.05)
    rx = {c.id: [] for c in peers.values()}          # (seq, t_send, t_recv)
    rtt = {c.id: [] for c in peers.values()}
    latest = {}
    wifi = []
    stop = threading.Event()
    os.makedirs(a.log_dir, exist_ok=True)
    log = P.RunLogger(os.path.join(a.log_dir, f"{a.run_id}_{a.rover}"),
                      meta=dict(test="T3 link probe", rover=a.rover, rate_hz=a.rate, clock=clock.info(),
                                wifi=wifi_info(), peers={k: v.ip for k, v in peers.items()}))

    def sender():
        k = 0
        nxt = time.monotonic()
        while not stop.is_set():
            k += 1
            for c in peers.values():
                d = dict(type="PROBE", s=me, seq=k, t=clock.now(), tm=time.monotonic())
                try:
                    sock.sendto(json.dumps(d).encode(), (c.ip, c.v2v_port))
                except OSError:
                    pass
            nxt += 1.0 / a.rate
            time.sleep(max(0.0, nxt - time.monotonic()))
    th = threading.Thread(target=sender, daemon=True)
    t0 = time.monotonic()
    th.start()
    next_row = t0
    next_wifi = t0
    pred_id = me - 1 if me > 0 else 1
    while time.monotonic() - t0 < a.duration:
        try:
            data, addr = sock.recvfrom(2048)
            d = json.loads(data.decode())
            if d.get("type") == "PROBE" and d.get("s") in rx:
                tr = clock.now()
                rx[d["s"]].append((d["seq"], d["t"], tr))
                if d["seq"] > latest.get(d["s"], (0, 0))[0]:
                    latest[d["s"]] = (d["seq"], d["t"])
                d2 = dict(type="ECHO", s=me, orig=d["s"], seq=d["seq"], tm=d["tm"])
                sock.sendto(json.dumps(d2).encode(), addr)
            elif d.get("type") == "ECHO" and d.get("s") in rtt:
                rtt[d["s"]].append(1000 * (time.monotonic() - d["tm"]))
        except (socket.timeout, ValueError):
            pass
        except OSError:
            break
        now_m = time.monotonic()
        if now_m >= next_row:
            next_row += 0.1
            now = clock.now()
            p, l0 = latest.get(pred_id), latest.get(0)
            log.row(t=round(now, 4), rover=a.rover, role="probe",
                    pred_seq=p[0] if p else "", pred_age=round(now - p[1], 4) if p else "",
                    lead_seq=l0[0] if l0 else "", lead_age=round(now - l0[1], 4) if l0 else "",
                    clock_offset_ms=clock.offset_ms_for_log())
        if now_m >= next_wifi:
            next_wifi += 5.0
            wifi.append(dict(t=round(now_m - t0, 1), **wifi_info()))
    stop.set()
    th.join(timeout=1.0)
    log.close()
    sock.close()
    if ts:
        ts.close()
    clock.close()
    out = dict(rover=a.rover, run_id=a.run_id, duration_s=a.duration, clock=clock.info(), wifi=wifi, links={})
    for sid, recs in rx.items():
        name = f"R{sid + 1}->{a.rover}"
        if not recs:
            out["links"][name] = dict(received=0)
            continue
        seqs = sorted({s for s, _, _ in recs})
        span = seqs[-1] - seqs[0] + 1
        ow = [1000 * (tr - tsn) for _, tsn, tr in recs]
        gaps = sorted(tr for _, _, tr in recs)
        outs = [g2 - g1 for g1, g2 in zip(gaps, gaps[1:]) if g2 - g1 > 0.5]
        out["links"][name] = dict(received=len(recs), loss_pct=round(100.0 * (1 - len(seqs) / span), 2),
                                  one_way_ms=dict(p50=pct(ow, 50), p95=pct(ow, 95), p99=pct(ow, 99), max=max(ow),
                                                  jitter_sd=round(statistics.pstdev(ow), 2)),
                                  rtt_ms=(dict(p50=pct(rtt[sid], 50), p95=pct(rtt[sid], 95), max=max(rtt[sid]))
                                          if rtt[sid] else None),
                                  outages_over_0p5s=len(outs), outage_max_s=(round(max(outs), 3) if outs else 0.0))
    with open(os.path.join(a.log_dir, f"{a.run_id}_{a.rover}_probe.json"), "w") as fh:
        json.dump(out, fh, indent=1, default=str)
    print("PROBE " + json.dumps(out, default=str), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
