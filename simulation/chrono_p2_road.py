#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
CHRONO-P2-ROAD  --  PLATOON-X Phase 2: a 6-vehicle platoon of identical HMMWVs on REAL / CURVED roads.

The Phase-1 longitudinal stack is kept as it is (frozen CACC + V2V through strategy_adapter, the
CHRONO-6 adaptive time gap, CHRONO-6B delay compensation, ACC fallback on the range sensor); Phase 2
adds the road (arc length instead of x), lateral control (pure pursuit / Stanley), curve speed limits,
a train-like leader, and the platoon of identical HMMWVs. Nothing in the Phase-1 files changes.

ROADS (pick one):
  --road s_curves                 built-in: straight, highway, s_curves, hairpins, urban, loop, ring, full_route
  --osm-file map.osm [--osm-name "NH 181"] [--osm-way 123456]       a real road from an OpenStreetMap export
  --osm-bbox S,W,N,E --osm-name "Road name"                          download that area first (internet)
  --xodr phase2/roads/sample_curvy.xodr [--xodr-road 1,2]           an OpenDRIVE road
  --list-roads                    show the built-in roads (and the named roads of --osm-file)
PLATOON: --n 6   number of identical HMMWVs (first = leader)
RUN:     --kinematic     fast twin, no Chrono (seconds; writes a PNG)     --watch  3-D window
         --view chase|top|side  --cam 1      --record DIR    --no-panel   --plain
         --speed 20  --a-lat 2.0  --delay 0.08  --loss 0.05  --blackout 50 3  --seed 42
         --lateral pp|stanley   --speed-mode train|individual   --ff pred|leader   --strategy baseline|dmpc|...
Examples:
  python chrono_p2_road.py --kinematic --road full_route
  python chrono_p2_road.py --watch --road hairpins --view top
  python chrono_p2_road.py --watch --xodr phase2/roads/sample_curvy.xodr
  python chrono_p2_road.py --watch --osm-file my_area.osm --osm-name "Mettupalayam Road" --traffic left
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from phase2 import road as R, road_osm as O, road_xodr as X, fleet as F      # noqa: E402
from phase2.control import PlatoonController, AccelTracker, SteerCalibrator, D0   # noqa: E402
from phase2.control import STUCK_T as STUCK_T_S                                  # noqa: E402
from phase2.kinematic import run_kinematic, plot_run, place_platoon, estimate_duration   # noqa: E402
import strategy_adapter as sa                                                  # noqa: E402

STEP = 2e-3
RENDER_EVERY = 15
SPAWN_Z = 1.0
COLS = ["L"] + [f"F{i}" for i in range(1, 12)]
PROGRESS_EVERY = 10.0           # s of simulated time between progress lines (Chrono runs are slow)
TIGHT_CURVE_R = 80.0            # m: the leader entering a curve this tight triggers the 'curve' advisory
LANE_WARN = 0.5                 # m: lateral error that triggers the 'lane_departure' advisory


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# ----------------------------------------------------------------------------- side channel (print-only)
class _P:
    """A vehicle sample for the string-stability monitor: along-road position, lateral offset, speed."""
    __slots__ = ("vid", "x", "y", "vx")

    def __init__(self, vid, x, y, vx):
        self.vid, self.x, self.y, self.vx = vid, x, y, vx


def settle_time(specs, v_cruise):
    """Launch ramp of the platoon + 25 s for the followers to open their gaps (monitor starts after)."""
    return v_cruise / (0.8 * min(sp.a_max for sp in specs)) + 25.0


def string_monitor_from_log(name, log, t_settle, specs):
    """Run the runtime string-stability monitor over the logged trajectory (x = arc length, y = lateral
    offset, so the pairs are the cars ahead/behind along the road). Print-only; None if unavailable."""
    try:
        import string_stability as SS
    except Exception:
        return None
    m = SS.monitor(name, t_settle=t_settle, couple_gap=90.0)
    if m is None:
        return None
    ids = [f"{COLS[i]}:{sp.kind}" for i, sp in enumerate(specs)]
    for r in log:
        m.update(r["t"], [_P(ids[i], r["s"][i], r["lat"][i], r["v"][i]) for i in range(len(r["s"]))])
    return m


class Advisor:
    """M3 RAG advisories for the Phase-2 run (print-only, never feeds control; same rag_advisor helper
    process as the Phase-1 scenarios). Each event is advised once."""

    def __init__(self, enabled, specs, road, blackout=None):
        self.on = False
        self.specs, self.road, self.blackout = specs, road, blackout
        self.done = set()
        if not enabled:
            return
        try:
            import rag_advisor
            self.ra = rag_advisor
            rag_advisor.prewarm()                   # starts the helper process; the run does not wait for it
            self.on = True
        except Exception as e:
            print(f"[advisory] off ({e})")

    def _ask(self, event, why):
        if not self.on or event in self.done:
            return
        self.done.add(event)
        try:
            self.ra.advise(event, self.ra.Q[event], why=why)
        except Exception as e:
            print(f"[advisory] {event}: {e}")

    def check(self, t, s, v, lat, modes, path):
        """s, v, lat: per vehicle; modes: per vehicle control mode strings."""
        if not self.on:
            return
        if self.blackout and t >= self.blackout[0]:
            self._ask("blackout", f"V2V blackout of {self.blackout[1]:.1f} s starting at t = {self.blackout[0]:.0f} s")
        for i, md in enumerate(modes):
            if i and t > 2.0 and str(md).startswith("ACC"):        # t < 2 s: no packet received yet (start-up)
                self._ask("lidar_fallback", f"t = {t:.1f} s: V2V dark for more than 0.5 s at {COLS[i]} "
                                            f"{self.specs[i].kind} - ACC on the range sensor")
                break
        if s and s[0] is not None:
            k = abs(path.curvature(s[0]))
            if k > 1.0 / TIGHT_CURVE_R:
                self._ask("curve", f"t = {t:.1f} s: leader entering a R {1.0 / k:.0f} m curve at {v[0]:.1f} m/s "
                                   f"with a {len(self.specs)}-vehicle platoon")
        for i, e in enumerate(lat):
            if abs(e) > LANE_WARN:
                self._ask("lane_departure", f"t = {t:.1f} s: {COLS[i]} {self.specs[i].kind} lateral error {e:+.2f} m")
                break

    def after_run(self, monitor):
        """String-stability advisory when the run's monitor saw a pair amplify."""
        if not self.on or monitor is None:
            return
        try:
            res = monitor.results()
            bad = [r for r in res if r.get("meaningful", True) and r["l2_ratio"] > 1.05]
            if bad:
                w = max(bad, key=lambda r: r["l2_ratio"])
                self._ask("string_stability", f"pair {w['pair']} amplified speed disturbances "
                                              f"(L2 gain {w['l2_ratio']:.2f}) on {self.road.name}")
        except Exception:
            pass


class Progress:
    """One line every PROGRESS_EVERY s of simulated time: where the leader is, the tightest gap, speed vs real
    time - so a long Chrono run is visibly alive (and can be stopped with Ctrl+C, results are still written)."""

    def __init__(self, duration, lane):
        self.duration, self.lane = duration, lane
        self.t_next = PROGRESS_EVERY
        self.w0 = time.time()
        self.hinted = False

    def step(self, t, ctrl, meas):
        if t < self.t_next:
            return
        self.t_next += PROGRESS_EVERY
        wall = max(1e-6, time.time() - self.w0)
        g = [x for x in ctrl.gaps_now()[1:] if x is not None]
        s0 = (ctrl.s[0] or 0.0) - getattr(ctrl, "s0_start", 0.0)
        Ltot = self.lane.length if not self.lane.closed else float("nan")
        pct = f" ({100.0 * s0 / Ltot:3.0f}%)" if Ltot == Ltot else ""
        rt = t / wall
        print(f"[run] t={t:6.1f}/{self.duration:.0f} s | leader {s0:6.0f} m{pct} {meas[0]['v']:4.1f} m/s | "
              f"min gap {min(g) if g else float('nan'):5.1f} m | wall {wall:5.0f} s ({rt:.2f}x real time)", flush=True)
        if not self.hinted and rt > 0:
            left = (self.duration - t) / rt
            if left > 300.0:
                print(f"      about {left / 60.0:.0f} min of wall time left - Ctrl+C stops the run and still prints "
                      f"the results; --duration 60 gives a shorter run")
            self.hinted = True


# ----------------------------------------------------------------------------- road selection
def build_road(a):
    if a.osm_bbox:
        bb = [float(v) for v in a.osm_bbox.split(",")]
        out = a.osm_file or os.path.join(HERE, "phase2", "roads", "osm_download.osm")
        print(f"[osm] downloading roads in bbox {bb} -> {out} ...")
        O.fetch_overpass(bb, out)
        a.osm_file = out
    if a.osm_file:
        way = [int(w) for w in a.osm_way.split(",")] if a.osm_way else None
        road, info = O.route_from_osm(a.osm_file, way_id=way, name=a.osm_name, ds=1.0, smooth_m=a.osm_smooth,
                                      traffic=a.traffic or "right")
        print(f"[osm] {info}")
        return road
    if a.xodr:
        ids = [x.strip() for x in a.xodr_road.split(",")] if a.xodr_road else None
        road, info = X.route_from_xodr(a.xodr, road_ids=ids, traffic=a.traffic)
        print(f"[xodr] {info}")
        return road
    return R.builtin_road(a.road, traffic=a.traffic or "right")


def list_roads(a):
    print("built-in roads:")
    for k, (_, closed, vlim, desc) in R.BUILTIN.items():
        print(f"  {k:12s} {'(closed loop) ' if closed else ''}{desc}  [limit {vlim:.0f} m/s]")
    if a.osm_file:
        print(f"\nnamed roads in {a.osm_file} (longest first):")
        for nm, nw, L, hw in O.list_roads(a.osm_file):
            print(f"  {nm:40s} {hw:12s} {nw:3d} ways  {L:8.1f} m")


# ----------------------------------------------------------------------------- outputs
def write_outputs(tag, log, summary, specs):
    base = os.path.join(HERE, f"p2_road_{tag}")
    with open(base + "_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, default=str)
    if log:
        with open(base + ".csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            hdr = ["t"]
            for i, sp in enumerate(specs):
                c = COLS[i]
                hdr += [f"{c}_s", f"{c}_v", f"{c}_x", f"{c}_y", f"{c}_gap", f"{c}_lat", f"{c}_h", f"{c}_mode"]
            w.writerow(hdr)
            for r in log:
                row = [r["t"]]
                for i in range(len(specs)):
                    row += [r["s"][i], r["v"][i], r["x"][i], r["y"][i], r["gap"][i], r["lat"][i], r["h"][i], r["mode"][i]]
                w.writerow(row)
    return base


def verdict(summary, road):
    tight = road.summary()["min_radius_m"] < 40.0
    lat_lim = 1.2 if tight else 0.75
    checks = {
        "no collision": not summary["collision"],
        "min bumper gap >= 2.0 m": min(g for g in summary["min_gap_m"] if g is not None) >= 2.0,
        f"max lateral error <= {lat_lim} m": max(summary["max_lat_err_m"]) <= lat_lim,
        "max lateral accel <= 2.6 m/s^2": max(summary["max_lat_acc"]) <= 2.6,
    }
    if "cannot drive" in str(summary.get("end", "")):
        checks["every vehicle can drive"] = False
    return all(checks.values()), checks


def print_summary(summary, specs, road, mode):
    print("=" * 100)
    print(f"  PHASE-2 ROAD RUN ({mode})   road: {road.name}   length {road.length:.0f} m   "
          f"min radius {road.summary()['min_radius_m']} m   end: {summary.get('end')}   t = {summary.get('sim_time_s')} s")
    print("=" * 100)
    print("  " + f"{'':24s}" + "".join(f"{COLS[i] + ' ' + sp.kind:>12s}" for i, sp in enumerate(specs)))
    for key, lab in (("min_gap_m", "min bumper gap (m)"), ("rms_spacing_err_m", "RMS spacing error (m)"),
                     ("max_lat_err_m", "max lateral error (m)"), ("max_lat_acc", "max lateral acc (m/s2)"),
                     ("max_h_s", "max time gap h (s)"), ("acc_fallback_s", "ACC fallback time (s)")):
        vals = summary[key]
        print("  " + f"{lab:24s}" + "".join(f"{('-' if v is None else v):>12}" for v in vals))
    ok, checks = verdict(summary, road)
    for k, v in checks.items():
        print(f"    [{'OK' if v else 'FAIL'}] {k}")
    partial = str(summary.get("end", "")).startswith("stopped")
    print(f"  PHASE-2 VERDICT{' (partial run - stopped early)' if partial else ''}: {'PASS' if ok else 'FAIL'}   "
          f"(distance driven by the leader: {summary['distance_m']} m)")
    print("=" * 100)


# ----------------------------------------------------------------------------- Chrono run
def run_chrono(a, road, lane, specs):
    try:
        import pychrono as chrono
        import pychrono.vehicle as veh
    except Exception:
        print("[FAIL] pychrono import - run in chrono_env, or use --kinematic")
        print(traceback.format_exc())
        sys.exit(1)
    Vec = getattr(chrono, "ChVector3d", None) or getattr(chrono, "ChVectorD")
    Quat = getattr(chrono, "ChQuaterniond", None) or getattr(chrono, "ChQuaternionD")
    Coord = getattr(chrono, "ChCoordsysd", None) or getattr(chrono, "ChCoordsys")

    system = chrono.ChSystemNSC()
    try:
        system.SetGravitationalAcceleration(Vec(0, 0, -9.81))
    except Exception:
        system.Set_G_acc(Vec(0, 0, -9.81))
    try:
        system.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)
        system.GetSolver().AsIterative().SetMaxIterations(150)
        system.SetMaxPenetrationRecoverySpeed(4.0)
    except Exception:
        pass

    s_c = place_platoon(lane, specs, gap=D0 + 3.0)        # 3 m extra: Chrono reference points differ by model
    vehicles, used = [], []
    for sp, s in zip(specs, s_c):
        x, y, h = lane.pose(s)
        v, model = F.build_chrono_vehicle(chrono, veh, system, sp, (x, y), h, SPAWN_Z)
        vehicles.append(v)
        used.append(model)
    for v in vehicles:
        v.Initialize()
    print("[fleet] " + ", ".join(f"{COLS[i]}={sp.kind}({m})" for i, (sp, m) in enumerate(zip(specs, used))))
    pt = [F.has_powertrain(v) for v in vehicles]
    nopt = [i for i, p_ in enumerate(pt) if p_ is False]
    if nopt:
        print("[fleet] WARNING: no powertrain for " + ", ".join(f"{COLS[i]} {specs[i].kind} ({used[i]})" for i in nopt)
              + " - they cannot drive; the run stops as soon as one is found stuck")
    bt = getattr(getattr(chrono, "ChCollisionSystem", object), "Type_BULLET", None)
    if bt is not None and hasattr(system, "SetCollisionSystemType"):
        system.SetCollisionSystemType(bt)

    dressed = a.watch and not a.plain
    if a.watch:
        mesh = getattr(chrono, "VisualizationType_MESH", None)
        for v in vehicles:
            for fn in ("SetChassisVisualizationType", "SetWheelVisualizationType", "SetTireVisualizationType"):
                try:
                    getattr(v, fn)(mesh)
                except Exception:
                    pass

    terrain = veh.RigidTerrain(system)
    mat = chrono.ChContactMaterialNSC()
    mat.SetFriction(0.9)
    mat.SetRestitution(0.01)
    x0, y0, x1, y1 = road.bbox(margin=150.0)
    patch = terrain.AddPatch(mat, Coord(Vec((x0 + x1) / 2, (y0 + y1) / 2, 0.0), Quat(1, 0, 0, 0)), x1 - x0, y1 - y0)
    SD = None
    if dressed:
        try:
            import scene_dress as SD
            print("[viz] ground texture =", SD.texture_patch(chrono, patch, "ground", (x1 - x0) / 6.0, (y1 - y0) / 6.0))
        except Exception as e:
            print("[viz] scene_dress off:", e)
            SD = None
    else:
        try:
            patch.SetColor(chrono.ChColor(0.36, 0.45, 0.30))
        except Exception:
            pass
    terrain.Initialize()
    if a.watch:
        from phase2.viz_road import RoadScenery
        tex = SD.texture_file("road") if SD is not None else None
        RoadScenery(chrono, system, road, texture=tex, trees=dressed)

    # --- measured geometry: axles -> centre, wheelbase, bumpers (overhangs from scene_dress presets)
    ctrl = PlatoonController(lane, specs, STEP, strategy=a.strategy, adaptive=not a.fixed_gap, v_cruise=a.speed,
                             a_lat=a.a_lat, comm_delay=a.delay, comm_loss=a.loss, seed=a.seed, lateral=a.lateral,
                             blackout=tuple(a.blackout) if a.blackout else None, outdir=HERE, ff=a.ff,
                             speed_mode=a.speed_mode, comp=not a.no_comp, fallback_v2=a.fallback_v2, fallback_v3=a.fallback_v3,
                             hdot_close=a.hdot_close)
    try:
        import scene_dress as _sd
        presets = _sd._PRESET
    except Exception:
        presets = {}
    geo = []
    for i, (v, sp) in enumerate(zip(vehicles, specs)):
        g = measure_geometry(chrono, veh, v, sp, presets)
        geo.append(g)
        ctrl.set_geometry(i, g["front"], g["rear"], g["wb"])
    ctrl.rebuild_followers(seed=a.seed, outdir=HERE)
    print("[geometry] " + "  ".join(f"{COLS[i]} wb={g['wb']:.2f} len={g['front'] + g['rear']:.2f}" for i, g in enumerate(geo)))

    vis = None
    dress = panel = rec = None
    cam = max(0, min(len(vehicles) - 1, a.cam))
    if a.watch:
        vis = veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle(f"PLATOON-X Phase 2  |  {road.name}")
        vis.SetWindowSize(1400, 860)
        vis.SetChaseCamera(Vec(0, 0, 1.75), 16.0, 4.0)
        if SD is not None:
            try:
                dress = SD.SceneDress(chrono, system, x0=x0, x1=x1, road_width=8.0, n_vehicles=len(vehicles),
                                      n_links=len(vehicles) - 1, scenery=False, markings=False)
                dress.prepare_vis(vis, stats=False)
            except Exception as e:
                print("[viz] dress off:", e)
                dress = None
        vis.Initialize()
        if dress is not None:
            dress.light_vis(vis, shadows=False)
        else:
            for fn in ("AddSkyBox", "AddTypicalLights"):
                try:
                    getattr(vis, fn)()
                except Exception:
                    pass
        vis.AttachVehicle(vehicles[cam].GetVehicle())
        try:
            vis.BindAll()
        except Exception:
            pass
        if dress is not None:
            dress.attach_vis(vis)
            if not a.no_panel:
                panel = SD.TelemetryLink(panel_config(specs, road))
        if a.record and SD is not None:
            rec = SD.FrameRecorder(vis, a.record, every=1, fps=1.0 / (RENDER_EVERY * STEP),
                                   panel_config=panel_config(specs, road))

    DI = getattr(veh, "DriverInputs")
    trk = [AccelTracker(sp, v_ref=20.0) for sp in specs]
    cal = [SteerCalibrator(sp.delta_max) for sp in specs]
    acc_f = [0.0] * len(vehicles)
    u_last = [0.0] * len(vehicles)
    duration = a.duration or (600.0 if lane.closed else estimate_duration(lane, ctrl, s_c[0]))
    print(f"[run] {duration:.0f} s simulated (Chrono runs slower than real time; --duration to shorten; "
          f"Ctrl+C stops early and still writes the results)")
    adv = Advisor(not a.no_advisory, specs, road, tuple(a.blackout) if a.blackout else None)
    prog = Progress(duration, lane)
    log, t_wall = [], time.time()
    end = "time"
    try:
        end = _chrono_loop(a, system, terrain, vehicles, vis, ctrl, geo, trk, cal, acc_f, u_last, DI, chrono, veh,
                           dress, panel, rec, Vec, specs, road, lane, cam, duration, log, adv, prog, used)
    except KeyboardInterrupt:
        end = "stopped by the user (Ctrl+C)"
        print(f"\n[run] {end} at t = {system.GetChTime():.1f} s - writing the results so far")
    if panel is not None:
        panel.close()
    out = ctrl.summary()
    out.update({"sim_time_s": round(system.GetChTime(), 2), "wall_s": round(time.time() - t_wall, 1), "end": end,
                "road": road.summary(), "fleet": [sp.kind for sp in specs], "chrono_models": used,
                "steer_gain_rad": [round(c.k, 3) for c in cal]})
    return out, log, adv


def _chrono_loop(a, system, terrain, vehicles, vis, ctrl, geo, trk, cal, acc_f, u_last, DI, chrono, veh,
                 dress, panel, rec, Vec, specs, road, lane, cam, duration, log, adv, prog, used=None):
    frame = 0
    while True:
        t = system.GetChTime()
        if t >= duration or (vis is not None and not vis.Run()):
            return "time" if t >= duration else "window closed"
        meas = []
        for i, v in enumerate(vehicles):
            m, d_meas = read_state(chrono, veh, v, geo[i])
            acc_f[i] += 0.05 * (m["a_raw"] - acc_f[i])
            m["a"] = acc_f[i]
            meas.append(m)
            cal[i].update(u_last[i], d_meas, m["v"])
        cmds = ctrl.step_control(t, meas)
        if ctrl.m["stuck"] is not None:                  # a car that cannot drive makes the run meaningless
            i, ts = ctrl.m["stuck"]
            mdl = used[i] if used else specs[i].kind
            print(f"\n[run] {COLS[i]} {specs[i].kind} ({mdl}) was asked to accelerate for {STUCK_T_S:.0f} s at t = {ts:.1f} s "
                  f"but stays below 0.2 m/s: its drive does not work in this Chrono build.")
            print("      Check the HMMWV model with:  python phase2/check_fleet_chrono.py")
            return f"stopped: {COLS[i]} {specs[i].kind} cannot drive"
        if frame % 25 == 0:                              # 20 Hz is plenty for the side channel
            adv.check(t, ctrl.s, [m["v"] for m in meas], [m["lat"] for m in meas],
                      [inf["mode"] for inf in ctrl.last["info"]], ctrl.path)
            prog.step(t, ctrl, meas)
        inputs = []
        for i, (a_des, delta) in enumerate(cmds):
            thr, brk = trk[i](a_des, meas[i]["a"], meas[i]["v"], STEP)
            u = cal[i].to_input(delta)
            u_last[i] = u
            di = DI()
            di.m_throttle, di.m_braking, di.m_steering = float(thr), float(brk), float(u)
            if hasattr(di, "m_clutch"):
                di.m_clutch = 0.0
            inputs.append(di)
        if frame % 50 == 0:
            g = ctrl.gaps_now()
            log.append({"t": round(t, 3), "s": [round(x, 3) for x in ctrl.s], "v": [round(m["v"], 3) for m in meas],
                        "x": [round(m["x"], 2) for m in meas], "y": [round(m["y"], 2) for m in meas],
                        "gap": [None if q is None else round(q, 3) for q in g], "lat": [round(m["lat"], 3) for m in meas],
                        "h": [None if inf["h"] is None else round(inf["h"], 3) for inf in ctrl.last["info"]],
                        "mode": [inf["mode"] for inf in ctrl.last["info"]]})
        terrain.Synchronize(t)
        for i, v in enumerate(vehicles):
            v.Synchronize(t, inputs[i], terrain)
        if vis is not None and frame % RENDER_EVERY == 0:
            draw(a, vis, dress, panel, rec, Vec, t, meas, ctrl, specs, road, cam, inputs)
            vis.Synchronize(t, inputs[cam])
            vis.BeginScene()
            vis.Render()
            vis.EndScene()
            if rec is not None:
                rec.grab(t, _caption(t, ctrl, meas, specs, road), _telemetry(t, ctrl, meas, specs))
        for v in vehicles:
            v.Advance(STEP)
        terrain.Advance(STEP)
        if vis is not None:
            vis.Advance(STEP)
        system.DoStepDynamics(STEP)
        frame += 1
        if not lane.closed and ctrl.s[0] is not None and ctrl.s[0] > lane.length - 40.0:
            return "end of road"
        if ctrl.m["collision"]:
            return "collision"


def measure_geometry(chrono, veh, v, sp, presets):
    """Axle centres from the spindles -> centre/front/rear axle offsets in the vehicle frame."""
    vv = v.GetVehicle()
    try:
        na = vv.GetNumberAxles()
        L, Rt = getattr(veh, "LEFT", 0), getattr(veh, "RIGHT", 1)
        ax = []
        for k in range(na):
            pl, pr = vv.GetSpindlePos(k, L), vv.GetSpindlePos(k, Rt)
            ax.append(((pl.x + pr.x) / 2, (pl.y + pr.y) / 2))
        pos = vv.GetChassisBody().GetPos()
        yaw = vv.GetChassisBody().GetRot().GetCardanAnglesXYZ().z
        c, s = math.cos(-yaw), math.sin(-yaw)

        def loc(p):
            dx, dy = p[0] - pos.x, p[1] - pos.y
            return (c * dx - s * dy, s * dx + c * dy)
        fa, ra = loc(ax[0]), loc(ax[-1])
        wb = abs(fa[0] - ra[0])
        fo, ro = presets.get(sp.preset, (sp.front_overhang, sp.rear_overhang, 0))[:2]
        cen = ((fa[0] + ra[0]) / 2, (fa[1] + ra[1]) / 2)
        return {"wb": wb, "front": wb / 2 + fo, "rear": wb / 2 + ro, "c": cen, "fa": fa, "ra": ra, "ok": True}
    except Exception as e:
        print(f"[geometry] {sp.kind}: spindles unavailable ({e}) - using class defaults")
        wb = sp.wheelbase
        return {"wb": wb, "front": wb / 2 + sp.front_overhang, "rear": wb / 2 + sp.rear_overhang,
                "c": (-wb / 2, 0.0), "fa": (0.0, 0.0), "ra": (-wb, 0.0), "ok": False}


def read_state(chrono, veh, v, g):
    vv = v.GetVehicle()
    body = vv.GetChassisBody()
    pos, rot = body.GetPos(), body.GetRot()
    yaw = rot.GetCardanAnglesXYZ().z
    vel = body.GetPosDt() if hasattr(body, "GetPosDt") else body.GetPos_dt()
    acc = body.GetPosDt2() if hasattr(body, "GetPosDt2") else chrono.ChVector3d(0, 0, 0)
    vb, ab = rot.RotateBack(vel), rot.RotateBack(acc)
    c, s = math.cos(yaw), math.sin(yaw)

    def world(p):
        return (pos.x + c * p[0] - s * p[1], pos.y + s * p[0] + c * p[1])
    cx, cy = world(g["c"])
    rx, ry = world(g["ra"])
    fx, fy = world(g["fa"])
    m = {"x": cx, "y": cy, "psi": yaw, "v": max(0.0, vb.x), "a_raw": ab.x, "xr": rx, "yr": ry, "xf": fx, "yf": fy}
    d_meas = None
    try:                                             # road-wheel angle from the front spindles (calibration)
        L, Rt = getattr(veh, "LEFT", 0), getattr(veh, "RIGHT", 1)
        cy_ax = rot.GetAxisY() if hasattr(rot, "GetAxisY") else rot.GetYaxis()
        angs = []
        for side in (L, Rt):
            q = vv.GetSpindleRot(0, side)
            ay = q.GetAxisY() if hasattr(q, "GetAxisY") else q.GetYaxis()
            d = math.atan2(cy_ax.x * ay.y - cy_ax.y * ay.x, cy_ax.x * ay.x + cy_ax.y * ay.y)
            if abs(d) > math.pi / 2:                 # this spindle's Y axis points the other way
                d = _wrap(d - math.pi)
            angs.append(d)
        d_meas = sum(angs) / len(angs)
    except Exception:
        d_meas = None
    return m, d_meas


# ----------------------------------------------------------------------------- render helpers
def panel_config(specs, road):
    cols = ["#e0e0e0", "#4fc3f7", "#81c784", "#ffb74d", "#ba68c8", "#f06292", "#90a4ae", "#fff176"]
    n = len(specs)
    return {"title": "PHASE 2  platoon on a real road", "subtitle": f"{road.name}  |  Project Chrono",
            "window": 30.0, "footnote": "gap = bumper to bumper along the road  |  lateral error = distance from the lane centre",
            "charts": [{"title": "Speed", "unit": "m/s",
                        "series": [[f"v{i}", COLS[i], cols[i % 8], "line"] for i in range(n)]},
                       {"title": "Gap to the vehicle ahead", "unit": "m",
                        "series": [[f"g{i}", COLS[i], cols[i % 8], "line"] for i in range(1, n)]},
                       {"title": "Lateral error", "unit": "m",
                        "series": [[f"e{i}", COLS[i], cols[i % 8], "line"] for i in range(n)]}]}


def _telemetry(t, ctrl, meas, specs):
    import scene_dress as SD
    Fm = SD.fmt
    g = ctrl.gaps_now()
    info = ctrl.last.get("info", [{}] * len(specs))
    rows = [["vehicle"] + [[sp.kind, ""] for sp in specs],
            ["speed"] + [[Fm(m["v"], "m/s", 1), ""] for m in meas],
            ["gap ahead"] + [["-", ""]] + [[Fm(g[i], "m", 1), "warn" if g[i] is not None and g[i] < 3.0 else ""]
                                           for i in range(1, len(specs))],
            ["time gap h"] + [["-", ""]] + [[Fm(info[i].get("h"), "s", 2), ""] for i in range(1, len(specs))],
            ["V2V age"] + [["-", ""]] + [[Fm((info[i].get("age") or 0) * 1000, "ms", 0),
                                          SD.level_from_age(info[i].get("age"))] for i in range(1, len(specs))],
            ["lateral error"] + [[Fm(m["lat"], "m", 2, True), "warn" if abs(m["lat"]) > 0.5 else ""] for m in meas],
            ["mode"] + [[info[i].get("mode", "-"), "crit" if "ACC" in str(info[i].get("mode")) else ""]
                        for i in range(len(specs))]]
    ser = {}
    for i, m in enumerate(meas):
        ser[f"v{i}"] = m["v"]
        ser[f"e{i}"] = m["lat"]
        if i > 0:
            ser[f"g{i}"] = g[i]
    acc = any("ACC" in str(x.get("mode")) for x in info)
    return {"t": t, "status": "V2V dark - ACC on the range sensor" if acc else "cooperative driving on the road",
            "level": "crit" if acc else "ok", "table": {"columns": COLS[:len(specs)], "rows": rows},
            "series": ser, "flags": {"shade": acc}}


def _caption(t, ctrl, meas, specs, road):
    s0 = ctrl.s[0] or 0.0
    k = ctrl.path.curvature(s0)
    rad = f"R {1.0 / abs(k):5.0f} m" if abs(k) > 1e-4 else "straight"
    g = ctrl.gaps_now()
    return (f"PLATOON-X Phase 2  t={t:6.1f}s  |  {road.name}  |  leader {meas[0]['v']:4.1f} m/s at s={s0:6.0f} m ({rad})  |  "
            f"gaps " + " ".join(f"{x:4.1f}" for x in g[1:]))


def draw(a, vis, dress, panel, rec, Vec, t, meas, ctrl, specs, road, cam, inputs):
    if a.view == "top":
        n = len(meas)
        cx = sum(m["x"] for m in meas) / n
        cy = sum(m["y"] for m in meas) / n
        try:
            vis.SetChaseCameraPosition(Vec(cx - 30.0, cy - 30.0, 75.0))
        except Exception:
            pass
    elif a.view == "side":
        m = meas[cam]
        try:
            vis.SetChaseCameraPosition(Vec(m["x"] - 22.0 * math.sin(m["psi"]), m["y"] + 22.0 * math.cos(m["psi"]), 5.0))
        except Exception:
            pass
    if dress is None:
        return
    info = ctrl.last.get("info", [{}] * len(meas))
    links = []
    for i in range(1, len(meas)):
        age = info[i].get("age") or 0.0
        links.append((i - 1, i, None, age, age > 0.5))
    labels = []
    for i, m in enumerate(meas):
        md = str(info[i].get("mode", ""))
        col = "white" if i == 0 else ("red" if "ACC" in md else ("amber" if "curve" in md else "green"))
        labels.append((i, f"{COLS[i]} {specs[i].kind} {m['v']:4.1f} m/s", col))
    dress.update(t, [(m["x"], m["y"]) for m in meas], links=links, beacons=None, labels=labels,
                 caption=_caption(t, ctrl, meas, specs, road))
    if panel is not None:
        panel.send(_telemetry(t, ctrl, meas, specs))


# ----------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="PLATOON-X Phase 2: a platoon of identical HMMWVs on real / curved roads")
    ap.add_argument("--road", default="s_curves", help=f"built-in road ({', '.join(R.BUILTIN)})")
    ap.add_argument("--osm-file", default=None)
    ap.add_argument("--osm-name", default=None)
    ap.add_argument("--osm-way", default=None, help="way id(s), comma separated")
    ap.add_argument("--osm-bbox", default=None, help="SOUTH,WEST,NORTH,EAST (downloads via Overpass)")
    ap.add_argument("--osm-smooth", type=float, default=10.0, help="smoothing of OSM corners (m)")
    ap.add_argument("--xodr", default=None)
    ap.add_argument("--xodr-road", default=None)
    ap.add_argument("--traffic", choices=["right", "left"], default=None, help="driving side (India: left)")
    ap.add_argument("--lane", type=int, default=1)
    ap.add_argument("--list-roads", action="store_true")
    ap.add_argument("--n", type=int, default=F.DEFAULT_N, help=f"number of identical HMMWVs (default {F.DEFAULT_N})")
    ap.add_argument("--kinematic", action="store_true", help="fast twin, no Chrono")
    ap.add_argument("--watch", action="store_true")
    ap.add_argument("--plain", action="store_true")
    ap.add_argument("--view", choices=["chase", "top", "side"], default="chase")
    ap.add_argument("--cam", type=int, default=1, help="vehicle the camera follows (0 = leader)")
    ap.add_argument("--no-panel", action="store_true")
    ap.add_argument("--record", default=None)
    ap.add_argument("--duration", type=float, default=None)
    ap.add_argument("--speed", type=float, default=20.0, help="cruise speed (m/s); curves are slower")
    ap.add_argument("--a-lat", type=float, default=2.0, help="max lateral acceleration in curves (m/s^2)")
    ap.add_argument("--delay", type=float, default=0.08)
    ap.add_argument("--loss", type=float, default=0.05)
    ap.add_argument("--blackout", nargs=2, type=float, default=None, metavar=("T0", "DUR"))
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--strategy", default="baseline", choices=sa.STRATEGIES,
                    help="follower law; sscacc = string-stable CACC (commanded-acceleration feed-forward)")
    ap.add_argument("--no-advisory", action="store_true", help="Chrono run without the M3 RAG advisories")
    ap.add_argument("--advise", action="store_true", help="kinematic run: also ask the M3 RAG advisories")
    ap.add_argument("--lateral", choices=["pp", "stanley"], default="pp")
    ap.add_argument("--speed-mode", choices=["train", "individual"], default="train")
    ap.add_argument("--ff", choices=["pred", "leader"], default="pred")
    ap.add_argument("--fixed-gap", action="store_true", help="no adaptive time gap (h = h_min)")
    ap.add_argument("--no-comp", action="store_true", help="no CHRONO-6B delay compensation")
    ap.add_argument("--fallback-v2", action="store_true",
                    help="upgraded ACC fallback (fallback2.py: hand-back fix, V2V/sensor cross-check, "
                         "confirm-before-switch, ACC gap 1.0 s)")
    ap.add_argument("--fallback-v3", action="store_true",
                    help="refined fallback (fallback2.FallbackV3 = --fallback-v2 + R1 fresh agreement clock + R2 "
                         "sensor-corrected CACC on position-only V2V faults)")
    ap.add_argument("--hdot-close", type=float, default=None,
                    help="closing rate of the adaptive time gap (s/s; default 0.2 as before, 0.02 closes slowly)")
    a = ap.parse_args()
    if a.list_roads:
        list_roads(a)
        return 0
    road = build_road(a)
    lane = road.drive_line(a.lane)
    if a.n < 2:
        ap.error("--n: a platoon needs at least 2 vehicles")
    specs = F.parse_fleet(F.homogeneous(a.n))
    sm = road.summary()
    print(f"[road] {sm['name']}: {sm['length_m']} m, min radius {sm['min_radius_m']} m, turning {sm['total_turning_deg']} deg, "
          f"lanes {sm['lanes']}, {sm['traffic']}-hand traffic  ->  driving lane {a.lane}")
    print(f"[platoon] {len(specs)} x HMMWV (leader first)")
    tag = (a.road if not (a.osm_file or a.xodr) else ("osm" if a.osm_file else "xodr"))
    if a.blackout:          # 2026-12-01: a blackout run no longer overwrites the plain run of the same road
        tag += f"_blackout{a.blackout[0]:g}-{a.blackout[1]:g}"
    if a.kinematic:
        t0 = time.time()
        out, log = run_kinematic(lane, specs, duration=a.duration, strategy=a.strategy, adaptive=not a.fixed_gap,
                                 v_cruise=a.speed, a_lat=a.a_lat, comm_delay=a.delay, comm_loss=a.loss, seed=a.seed,
                                 lateral=a.lateral, blackout=tuple(a.blackout) if a.blackout else None, outdir=HERE,
                                 ff=a.ff, speed_mode=a.speed_mode, comp=not a.no_comp,
                                 fallback_v2=a.fallback_v2, fallback_v3=a.fallback_v3, hdot_close=a.hdot_close)
        out["wall_s"] = round(time.time() - t0, 1)
        print_summary(out, specs, road, "kinematic twin")
        base = write_outputs(tag + "_kin", log, out, specs)
        ssm = string_monitor_from_log(f"Phase 2 {road.name} kinematic [{a.strategy}]", log,
                                      settle_time(specs, a.speed), specs)
        if ssm is not None:
            ssm.report(base + "_ss_monitor.json")
        if a.advise:                                    # same events as a Chrono run, from the logged run
            adv = Advisor(True, specs, road, tuple(a.blackout) if a.blackout else None)
            for r in log:
                adv.check(r["t"], r["s"], r["v"], r["lat"], r["mode"], lane)
            adv.after_run(ssm)
        try:
            png = plot_run(lane, log, specs, base + ".png", title=f"Phase 2 kinematic twin - {road.name}")
            print(f"  figure: {png}")
        except Exception as e:
            print(f"  (no figure: {e})")
        print(f"  data:   {base}.csv  +  {base}_summary.json")
        return 0
    out, log, adv = run_chrono(a, road, lane, specs)
    print_summary(out, specs, road, "Project Chrono")
    base = write_outputs(tag, log, out, specs)
    ssm = string_monitor_from_log(f"Phase 2 {road.name} Chrono [{a.strategy}]", log, settle_time(specs, a.speed),
                                  specs)
    if ssm is not None:
        ssm.report(base + "_ss_monitor.json")
    adv.after_run(ssm)
    print(f"  data: {base}.csv  +  {base}_summary.json   (wall {out['wall_s']} s)   steering gains {out['steer_gain_rad']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
