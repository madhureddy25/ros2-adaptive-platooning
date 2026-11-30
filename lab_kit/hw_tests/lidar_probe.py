#!/usr/bin/env python3
"""
lidar_probe.py - sample the LiDAR of one rover (no motion). Used by T4b, the static LiDAR-to-tape calibration.

    python3 hw_tests/lidar_probe.py --rover R2 --seconds 3            # one sample: LIDAR {json}
    python3 hw_tests/lidar_probe.py --rover R2 --cal 0.4,0.6,0.8,1.0,1.5,2.0 --write
        interactive: put a flat target square to the rover at each TAPE distance (front bumper -> target face),
        press Enter; fits  sensor = scale * tape + offset  and (with --write) stores lidar_offset_m / lidar_scale in
        rover_lab/rover_calib.json. The runtime then uses  clear gap = (sensor - offset) / scale.
The laptop orchestrator (`orchestrator.py lidarcal`) does the same over SSH and keeps rover_calib.json on the laptop.
"""
from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
import time

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)

from rover_lab import config as C  # noqa: E402
from rover_lab.lidar import make_lidar  # noqa: E402


def sample(lid, seconds: float) -> dict:
    gaps, rears = [], []
    last, n = None, 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        r = lid.read()
        if r.stamp != last:
            last = r.stamp
            n += 1
            if r.valid:
                gaps.append(r.gap)
            if r.rear_gap is not None:
                rears.append(r.rear_gap)
        time.sleep(0.02)
    d = dict(scans=n, hz=round(n / seconds, 2), valid_pct=round(100.0 * len(gaps) / max(1, n), 1))
    if gaps:
        d.update(mean_m=round(statistics.mean(gaps), 4), median_m=round(statistics.median(gaps), 4),
                 sd_mm=round(1000 * statistics.pstdev(gaps), 2), min_m=round(min(gaps), 4), max_m=round(max(gaps), 4))
    if rears:
        d["rear_median_m"] = round(statistics.median(rears), 4)
    return d


def fit(pairs):
    """Least squares sensor = scale * tape + offset."""
    xs, ys = [p[0] for p in pairs], [p[1] for p in pairs]
    n = len(xs)
    xm, ym = sum(xs) / n, sum(ys) / n
    sxx = sum((x - xm) ** 2 for x in xs)
    scale = sum((x - xm) * (y - ym) for x, y in zip(xs, ys)) / sxx if sxx > 0 else 1.0
    off = ym - scale * xm
    res = [y - (scale * x + off) for x, y in pairs]
    return dict(scale=round(scale, 4), offset_m=round(off, 4), max_resid_mm=round(1000 * max(abs(r) for r in res), 1),
                points=[dict(tape=x, sensor=y) for x, y in pairs])


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rover", required=True, choices=list(C.ORDER))
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--cal", default="", help="tape distances (m), comma separated: interactive calibration")
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--lidar", default=None, choices=["ld19", "lab"])
    a = ap.parse_args(argv)
    cfg = C.load(a.rover, overrides={"lidar_backend": a.lidar} if a.lidar else None)
    lid = make_lidar(cfg.hw)
    if not lid.start():
        print("LIDAR " + json.dumps(dict(error="no scans")))
        return 1
    try:
        if not a.cal:
            print("LIDAR " + json.dumps(dict(rover=a.rover, **sample(lid, a.seconds))), flush=True)
            return 0
        pairs = []
        for d in [float(x) for x in a.cal.split(",")]:
            input(f"target at {d:.2f} m (tape, bumper to target) - press Enter ")
            s = sample(lid, a.seconds)
            print(f"  sensor median {s.get('median_m')} m, sd {s.get('sd_mm')} mm, valid {s['valid_pct']} %")
            if "median_m" in s:
                pairs.append((d, s["median_m"]))
        if len(pairs) < 3:
            print("need at least 3 valid points")
            return 1
        f = fit(pairs)
        print("FIT " + json.dumps(f))
        if a.write:
            p = C.save_calibration(a.rover, dict(lidar_offset_m=f["offset_m"], lidar_scale=f["scale"]),
                                   note=f"T4b {time.strftime('%Y-%m-%d %H:%M')}: offset {f['offset_m']} scale "
                                        f"{f['scale']} max resid {f['max_resid_mm']} mm")
            print(f"written to {p} (copy it to the laptop / other rovers)")
        return 0
    finally:
        lid.stop()


if __name__ == "__main__":
    sys.exit(main())
