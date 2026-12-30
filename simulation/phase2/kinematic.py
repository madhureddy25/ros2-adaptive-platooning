# -*- coding: utf-8 -*-
"""
phase2/kinematic.py  --  fast twin of the Phase-2 platoon (no Chrono needed).

Kinematic bicycle model per vehicle (rear-axle reference, no tyre slip) with a first-order
acceleration lag tau (vehicle class), a 0.12 s steering lag, and the class acceleration /
steering limits. It runs the SAME PlatoonController as the Chrono runner, so roads, controllers and
fleets can be checked in seconds (and it is what the unit tests use). Not a substitute for the Chrono
run: no tyre forces, load transfer, engine or gearbox.
"""
from __future__ import annotations

import math

from .control import PlatoonController, D0


class KinVehicle:
    STEER_TAU = 0.12

    def __init__(self, spec, path, s_center):
        self.sp = spec
        self.wb = spec.wheelbase
        x, y, h = path.pose(s_center)
        self.psi = h
        self.xr = x - 0.5 * self.wb * math.cos(h)
        self.yr = y - 0.5 * self.wb * math.sin(h)
        self.v = 0.0
        self.a = 0.0
        self.delta = 0.0
        self.drive_ok = True            # test hook: False = no drive torque (a broken powertrain)

    def meas(self):
        c, s = math.cos(self.psi), math.sin(self.psi)
        return {"x": self.xr + 0.5 * self.wb * c, "y": self.yr + 0.5 * self.wb * s, "psi": self.psi,
                "v": self.v, "a": self.a, "xr": self.xr, "yr": self.yr,
                "xf": self.xr + self.wb * c, "yf": self.yr + self.wb * s}

    def step(self, a_cmd, delta_cmd, dt):
        sp = self.sp
        a_cmd = max(sp.a_min, min(sp.a_max, a_cmd))
        if not self.drive_ok:
            a_cmd = min(0.0, a_cmd)
        self.a += (dt / max(sp.tau, dt)) * (a_cmd - self.a)
        if self.v <= 0.0 and self.a < 0.0:
            self.a = 0.0
        self.v = max(0.0, self.v + self.a * dt)
        d = max(-sp.delta_max, min(sp.delta_max, delta_cmd))
        self.delta += (dt / self.STEER_TAU) * (d - self.delta)
        self.xr += self.v * math.cos(self.psi) * dt
        self.yr += self.v * math.sin(self.psi) * dt
        self.psi += self.v * math.tan(self.delta) / self.wb * dt


def place_platoon(path, specs, s_lead=None, gap=D0):
    """Centre arc positions so that bumper gaps are `gap` and the last car starts on the road."""
    fr = [sp.front_overhang + sp.wheelbase / 2 for sp in specs]
    re = [sp.rear_overhang + sp.wheelbase / 2 for sp in specs]
    offs = [0.0]
    for i in range(1, len(specs)):
        offs.append(offs[-1] + re[i - 1] + gap + fr[i])
    if s_lead is None:
        s_lead = offs[-1] + re[-1] + 3.0
    return [s_lead - o for o in offs]


def estimate_duration(path, ctrl, s_start, stop_margin=40.0):
    """Travel time of the leader along its speed profile (+ launch + 35 % for the train mode)."""
    i0 = int(s_start / path.ds)
    i1 = max(i0 + 1, int((path.length - stop_margin) / path.ds))
    v = ctrl.limits.v[i0:i1]
    t = float((path.ds / v.clip(min=1.0)).sum())
    return min(1800.0, 1.35 * t + ctrl.ramp + 10.0)


def run_kinematic(path, specs, duration=None, step=0.01, log_every=0.1, stop_margin=40.0, faults=None,
                  stop_on_stuck=True, **kw):
    """Run the fast twin. Returns (summary dict, log list of dicts).
    faults: {vehicle index: "no_drive"} - that car gets no drive torque (test of the guards).
    stop_on_stuck: end the run when a car cannot drive (False keeps going, to test the collision guard)."""
    ctrl = PlatoonController(path, specs, step, **kw)
    s0 = place_platoon(path, specs)
    cars = [KinVehicle(sp, path, s) for sp, s in zip(specs, s0)]
    for i, f in (faults or {}).items():
        if f == "no_drive":
            cars[i].drive_ok = False
    if duration is None:
        duration = 600.0 if path.closed else estimate_duration(path, ctrl, s0[0], stop_margin)
    log, t, k = [], 0.0, 0
    every = max(1, int(round(log_every / step)))
    end_reason = "time"
    while t < duration:
        meas = [c.meas() for c in cars]
        cmds = ctrl.step_control(t, meas)
        if k % every == 0:
            g = ctrl.gaps_now()
            log.append({"t": round(t, 3),
                        "s": [round(x, 3) for x in ctrl.s], "v": [round(m["v"], 3) for m in meas],
                        "x": [round(m["x"], 2) for m in meas], "y": [round(m["y"], 2) for m in meas],
                        "gap": [None if q is None else round(q, 3) for q in g],
                        "lat": [round(m["lat"], 3) for m in meas],
                        "h": [None if inf["h"] is None else round(inf["h"], 3) for inf in ctrl.last["info"]],
                        "mode": [inf["mode"] for inf in ctrl.last["info"]]})
        for c, (a, d) in zip(cars, cmds):
            c.step(a, d, step)
        t += step
        k += 1
        if not path.closed and ctrl.s[0] > path.length - stop_margin:
            end_reason = "end of road"
            break
        if stop_on_stuck and ctrl.m["stuck"] is not None:
            end_reason = f"vehicle {ctrl.m['stuck'][0]} cannot drive"
            break
        if ctrl.m["collision"]:
            end_reason = "collision"
            break
    out = ctrl.summary()
    out.update({"sim_time_s": round(t, 2), "end": end_reason, "road": path.summary(),
                "fleet": [sp.kind for sp in specs]})
    return out, log


def plot_run(path, log, specs, png, title=""):
    """Top view + speed / gap / lateral error figure (matplotlib)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cols = ["#e0e0e0", "#4fc3f7", "#81c784", "#ffb74d", "#ba68c8", "#f06292", "#90a4ae", "#fff176"]
    fig = plt.figure(figsize=(14, 8), facecolor="#10161f")
    gs = fig.add_gridspec(3, 2, width_ratios=[1.25, 1.0])
    ax0 = fig.add_subplot(gs[:, 0])
    ax0.plot(path.xy[:, 0], path.xy[:, 1], color="#555", lw=6, solid_capstyle="round", zorder=1)
    ax0.plot(path.xy[:, 0], path.xy[:, 1], color="#bbb", lw=0.6, ls="--", zorder=2)
    for i in range(len(specs)):
        ax0.plot([r["x"][i] for r in log], [r["y"][i] for r in log], color=cols[i % 8], lw=1.0, zorder=3,
                 label=f"{'L' if i == 0 else 'F%d' % i} {specs[i].kind}")
    ax0.set_aspect("equal")
    ax0.set_title("route + vehicle paths", color="w")
    ax0.legend(fontsize=8, facecolor="#1b2430", labelcolor="w")
    T = [r["t"] for r in log]
    for j, (key, ttl, unit) in enumerate((("v", "speed", "m/s"), ("gap", "bumper gap to the car ahead", "m"),
                                          ("lat", "lateral error from the lane centre", "m"))):
        ax = fig.add_subplot(gs[j, 1])
        for i in range(len(specs)):
            ys = [r[key][i] for r in log]
            if all(y is None for y in ys):
                continue
            ax.plot(T, [float("nan") if y is None else y for y in ys], color=cols[i % 8], lw=1.0)
        ax.set_title(f"{ttl} ({unit})", color="w", fontsize=9)
    for ax in fig.axes:
        ax.set_facecolor("#1b2430")
        ax.tick_params(colors="#ccc", labelsize=8)
        for sp in ax.spines.values():
            sp.set_color("#445")
    fig.suptitle(title, color="w")
    fig.tight_layout()
    fig.savefig(png, dpi=110, facecolor=fig.get_facecolor())
    plt.close(fig)
    return png
