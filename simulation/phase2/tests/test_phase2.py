# -*- coding: utf-8 -*-
"""
Phase-2 self-test (no Chrono needed, ~1-2 min). Writes nothing into the project folder.
    python phase2/tests/test_phase2.py
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HERE)

from phase2 import road as R, road_osm as O, road_xodr as X, fleet as F      # noqa: E402
from phase2.kinematic import run_kinematic                                    # noqa: E402

DATA = os.path.join(HERE, "phase2", "tests", "data")
RESULTS = []


def check(name, cond, detail=""):
    RESULTS.append((name, bool(cond)))
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}  {detail}")


def test_roads():
    print("roads")
    for name in R.BUILTIN:
        p = R.builtin_road(name)
        clr = p.self_clearance(60.0)
        check(f"built-in '{name}' builds, no self-overlap", p.length > 100 and clr > 30.0,
              f"L={p.length:.0f} m  clearance={clr:.0f} m")
    p = R.builtin_road("loop")
    check("loop closes", p.closed and math.hypot(*(p.xy[-1] - p.xy[0])) < 1.0)
    p = R.builtin_road("s_curves")
    x, y, h = p.pose(400.0)
    s, lat = p.project(x - 1.3 * math.sin(h), y + 1.3 * math.cos(h), s_hint=395.0)
    check("projection returns arc length and lateral offset", abs(s - 400.0) < 0.05 and abs(lat - 1.3) < 0.01,
          f"s={s:.3f} lat={lat:.3f}")
    d = p.drive_line(1)
    _, off = d.project(x, y, 400.0)
    check("right-hand lane centre is 1.75 m right of the centre line", abs(off - 1.75) < 0.02)
    v = R.builtin_road("hairpins").speed_profile(20.0, a_lat=2.0)
    check("curve speed limit in a R 28 m hairpin ~ sqrt(2*28)", abs(v.min() - math.sqrt(2 * 28)) < 0.4, f"{v.min():.2f} m/s")


def test_osm():
    print("OpenStreetMap")
    f = os.path.join(DATA, "synthetic_curvy.osm")
    rows = O.list_roads(f)
    check("named roads listed", rows[0][0] == "Test Ghat Road" and rows[0][1] == 2)
    road, info = O.route_from_osm(f, name="ghat", traffic="left")
    x, y, _ = road.pose(road.length)
    check("two ways (one reversed) chained into one route", info["ways"] == 2 and abs(road.length - 1657) < 5,
          f"L={road.length:.1f}")
    check("lat/lon -> metres", abs(x - 1600.0) < 1.0 and abs(y - 60 * math.sin(10)) < 1.0, f"end=({x:.1f},{y:.1f})")
    check("maxspeed tag read (50 km/h)", abs(info["maxspeed_mps"] - 13.89) < 0.01)


def test_xodr(tmp):
    print("OpenDRIVE")
    f = X.write_sample(os.path.join(tmp, "sample.xodr"))
    xd = X.parse_xodr(f)
    types = {g["type"] for r in xd["roads"].values() for g in r["geoms"]}
    check("all five geometry types parsed", types == {"line", "arc", "spiral", "poly3", "paramPoly3"}, str(sorted(types)))
    road, info = X.route_from_xodr(xd)
    import numpy as np
    steps = np.hypot(*np.diff(road.xy, axis=0).T)
    check("roads 1 -> 2 followed by link, continuous", info["roads"] == ["1", "2"] and steps.max() < 0.6,
          f"L={road.length:.0f} m")
    check("speed limit from the file (60 km/h)", abs(road.speed_limit - 16.667) < 0.01)
    check("tightest radius = the 1/60 arc", abs(road.summary()["min_radius_m"] - 60.0) < 2.0)


def test_platoon():
    print("6-vehicle platoon of identical HMMWVs (kinematic twin)")
    specs = F.parse_fleet()
    check("the platoon is six identical HMMWVs", len(specs) == 6 and all(sp.kind == "HMMWV" for sp in specs))
    lane = R.builtin_road("s_curves").drive_line(1)
    t0 = time.time()
    out, log = run_kinematic(lane, specs, duration=70.0, v_cruise=20.0, seed=42)
    check("no collision on the S-curves", not out["collision"])
    check("lane keeping |error| < 0.3 m", max(out["max_lat_err_m"]) < 0.3, str(out["max_lat_err_m"]))
    check("lateral acceleration within the 2 m/s^2 design limit (+0.2)", max(out["max_lat_acc"]) <= 2.2)
    check("launch keeps >= 3.5 m bumper gaps", min(out["min_gap_m"][1:]) >= 3.5,
          str(out["min_gap_m"]))
    check("formation kept: RMS spacing error < 1.0 m", max(x for x in out["rms_spacing_err_m"][1:]) < 1.0,
          str(out["rms_spacing_err_m"]))
    check("identical vehicles: one time-gap floor (0.5 s) and no vehicle above the 1.2 s cap",
          all(sp.h_min == 0.5 for sp in specs) and max(out["max_h_s"][1:]) <= 1.2 + 1e-6, str(out["max_h_s"]))
    out2, _ = run_kinematic(lane, specs, duration=70.0, v_cruise=20.0, seed=42, blackout=(45.0, 3.0))
    check("3 s V2V blackout in the curves: ACC fallback engages, no collision",
          not out2["collision"] and max(out2["acc_fallback_s"]) > 2.0, f"fallback {out2['acc_fallback_s']}")
    print(f"  ({time.time() - t0:.0f} s)")


def _worst_gain(strategy, w=1.5, duration=110.0):
    """Straight road, 6 x HMMWV, fixed h, leader speed +-1.5 m/s at w: worst car-to-car L2 gain (t > 45 s)."""
    import contextlib
    import io
    import numpy as np
    specs = F.parse_fleet()
    lane = R.RoadPath(np.c_[np.linspace(0, 6000, 3001), np.zeros(3001)], ds=0.5, name="ss_test").drive_line(1)
    prof = (lambda t, vt: vt + (1.5 * math.sin(w * (t - 30.0)) if t > 30.0 else 0.0))
    with contextlib.redirect_stdout(io.StringIO()):
        out, log = run_kinematic(lane, specs, duration=duration, v_cruise=20.0, seed=7, strategy=strategy,
                                 adaptive=False, lead_profile=prof)
    T = np.array([r["t"] for r in log])
    V = np.array([r["v"] for r in log])
    A = np.diff(V[T > 45.0], axis=0) / 0.1
    return max(math.sqrt(np.sum(A[:, i] ** 2) / np.sum(A[:, i - 1] ** 2)) for i in range(1, 6)), out


def test_string_stability():
    print("string stability (kinematic twin, leader disturbance 1.5 rad/s)")
    gb, _ = _worst_gain("baseline")
    gs, out = _worst_gain("sscacc")
    check("frozen CACC (baseline) amplifies inside its band (theory: peak 1.17-1.27)", gb > 1.05, f"worst {gb:.3f}")
    check("sscacc attenuates every pair (theory: 1/|1+jwh| = 0.80)", gs <= 1.0 and not out["collision"],
          f"worst {gs:.3f}")
    from phase2.control import PlatoonController
    lane = R.builtin_road("straight").drive_line(1)
    pc = PlatoonController(lane, F.parse_fleet(), 0.01, strategy="sscacc")
    floors = pc.h_floor_ss[1:]
    check("sscacc in Phase 2: per-pair proven floors applied, no delay compensation",
          all(f is not None and f >= sp.h_min for f, sp in zip(floors, pc.specs[1:])) and not pc.comp,
          str([round(f, 2) for f in floors]))


def test_faults():
    """2026-11-28 Chrono run: a vehicle without a working powertrain stood still, the car behind (sscacc) crept into it."""
    print("fault injection: vehicle F2 cannot drive, sscacc")
    import contextlib
    import io
    specs = F.parse_fleet()
    lane = R.builtin_road("s_curves").drive_line(1)
    with contextlib.redirect_stdout(io.StringIO()):
        out, _ = run_kinematic(lane, specs, duration=25.0, v_cruise=20.0, seed=42, strategy="sscacc",
                               faults={2: "no_drive"}, stop_on_stuck=False)
    check("no collision behind the stuck vehicle (predecessor check + collision guard)", not out["collision"],
          f"min gap of F3 {out['min_gap_m'][3]} m")
    check("the stuck vehicle is detected", out["stuck"] is not None and out["stuck"][0] == 2, str(out["stuck"]))


def main():
    import tempfile
    tmp = tempfile.mkdtemp(prefix="p2test_")
    test_roads()
    test_osm()
    test_xodr(tmp)
    test_platoon()
    test_string_stability()
    test_faults()
    n_ok = sum(1 for _, ok in RESULTS if ok)
    print(f"\nPHASE-2 SELF-TEST: {n_ok}/{len(RESULTS)} passed -> {'PASS' if n_ok == len(RESULTS) else 'FAIL'}")
    return 0 if n_ok == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
