# -*- coding: utf-8 -*-
"""
phase2/control.py  --  how the Phase-2 platoon drives on a curved road.

LONGITUDINAL (kept exactly as Phase 1, only the coordinate changes):
  * every vehicle's position is its ARC LENGTH s along the lane centre line, so "x" in the frozen
    CACC / V2V messages becomes s; the gap is bumper-to-bumper along the road;
  * the follower law is the frozen controller through strategy_adapter (baseline CACC, or
    dmpc / consensus / event / ftc / marl), with the CHRONO-6 adaptive time gap (same constants,
    KGAIN = 7) and the vehicle's floor h_min (0.5 s for the HMMWV);
  * V2V dark for > 0.5 s -> ACC on the forward range sensor (acc_fallback tracker + law, unchanged);
  * NEW: a curve speed cap - no vehicle exceeds sqrt(a_lat_max / |kappa|) ahead of it.
LATERAL (new): pure pursuit on the rear axle (default) or Stanley on the front axle, both with the
  look-ahead growing with speed; the steering command is a road-wheel angle, mapped to the Chrono
  steering input with a gain that is calibrated online from the measured wheel angle.
LEADER: follows the curvature-limited speed profile of the road (brakes BEFORE curves), and never
  accelerates or brakes harder than 80 % of what the vehicles can (headroom for the followers).
FEED-FORWARD: the PREDECESSOR's acceleration (ff="pred", Ploeg-style predecessor-following CACC, the usual
  topology for longer strings); ff="leader" = the Phase-1 leader feed-forward.

Mode-agnostic: PlatoonController.step() takes measurements and returns (a_des, delta) per vehicle;
kinematic.py and chrono_p2_road.py supply the vehicles.
"""
from __future__ import annotations

import math
import os
import sys
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from src.v2v_network import V2VNetwork, V2VMessage      # frozen Phase-1 (read-only use)
import strategy_adapter as sa                            # frozen controllers behind one interface
import acc_fallback as AF                                # ACC fallback law + tracker (unchanged)
import fallback2 as F2                                   # upgraded switching (fallback_v2=True; 2026-11-29)
import range_sensor as rs                                # forward range sensor model (unchanged)

# ---- CHRONO-6 adaptive time-gap law: SAME constants as chrono_six_adaptive.py ----
H0, HMAX, S0, KGAIN = 0.5, 1.2, 0.10, 7.0
PEAK_THRESH, HDOT_MAX, IA_EMA_TAU, PEAK_WIN = 0.25, 0.20, 1.0, 1.0
# ---- ACC fallback switching: SAME as chrono_six_adaptive.py ----
FB_ON, FB_OFF, FB_HOLD, FB_BLEND, ACC_H0 = 0.50, 0.25, 0.50, 0.50, 0.90
# ---- collision guard (every strategy; added 2026-11-28 after a Chrono run in which a vehicle built without a
#      working powertrain stood still and the car behind crept into it): on the forward range sensor, never accelerate
#      towards a car closer than GUARD_GAP, and when closing brake at least hard enough to stop the closing
#      GUARD_MARGIN before contact. Inactive in normal following (needs > 0.5 m/s^2 of required braking).
GUARD_MARGIN, GUARD_GAP, GUARD_MIN_NEED = 1.0, 3.0, 0.5
# ---- stuck-vehicle check: a car asked to accelerate (> 0.3 m/s^2) for 3 s that stays below 0.2 m/s, with
#      room ahead, cannot drive (e.g. a Chrono model built without a powertrain) -> the run is stopped
STUCK_A, STUCK_V, STUCK_T, STUCK_ROOM = 0.3, 0.2, 3.0, 5.0
KP_V = 1.0                         # leader speed loop (same as the Phase-1 scenarios)
D0 = 4.0                           # standstill bumper gap (m), Phase-1 STANDSTILL_DIST


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compensate(m, t):
    """CHRONO-6B delay compensation, same formula: extrapolate a stale packet to 'now'
    (x + v*age + a*age^2/2). Corrects the INPUT of the frozen CACC, not the controller. Without it the
    follower keeps ~v*info-age (about 2.7 m at 20 m/s, 0.13 s) more gap than it intends."""
    if m is None:
        return None
    ia = max(0.0, t - m.sim_time)
    return V2VMessage(sender_id=m.sender_id, sequence_number=m.sequence_number, sim_time=m.sim_time,
                      x=m.x + m.velocity * ia + 0.5 * m.acceleration * ia * ia,
                      velocity=m.velocity + m.acceleration * ia, acceleration=m.acceleration)


class AdaptiveGap:
    """h = clip(H0 + KGAIN*(mean info-age - S0)), peak override, |dh/dt| <= HDOT_MAX, floor h_min."""

    def __init__(self, step, h_min=H0, adaptive=True, hdot_close=None):
        self.step = step
        self.hdot_close = HDOT_MAX if hdot_close is None else float(hdot_close)   # closing rate (U4); opens at HDOT_MAX
        self.h_min = max(H0, float(h_min))
        self.h_max = max(HMAX, self.h_min + 0.7)
        self.h = self.h_min
        self.mean = 0.0
        self.win = deque()
        self.k = max(1, int(round(PEAK_WIN / step)))
        self.adaptive = adaptive

    def update(self, age):
        a = self.step / IA_EMA_TAU
        self.mean = (1.0 - a) * self.mean + a * age
        self.win.append(age)
        if len(self.win) > self.k:
            self.win.popleft()
        if not self.adaptive:
            self.h = self.h_min
            return self.h
        tgt = max(self.h_min, min(self.h_max, H0 + KGAIN * (self.mean - S0)))
        if max(self.win) > PEAK_THRESH:
            tgt = self.h_max
        self.h += max(-self.hdot_close * self.step, min(HDOT_MAX * self.step, tgt - self.h))
        return self.h


class SpeedLimits:
    """Curvature speed profile of the lane + preview minimum ahead."""

    def __init__(self, path, v_max, a_lat=2.0, a_dec=1.5, a_acc=1.0):
        self.path = path
        self.v = path.speed_profile(v_max, a_lat=a_lat, a_dec=a_dec, a_acc=a_acc)
        self.a_lat = a_lat

    def _i(self, s):
        if self.path.closed:
            return int(round((s % self.path.length) / self.path.ds)) % self.path.n
        return min(self.path.n - 1, max(0, int(round(s / self.path.ds))))

    def at(self, s):
        return float(self.v[self._i(s)])

    def preview(self, s, horizon):
        n = max(1, int(horizon / self.path.ds))
        i = self._i(s)
        if self.path.closed:
            idx = (np.arange(i, i + n + 1)) % self.path.n
        else:
            idx = np.arange(i, min(self.path.n, i + n + 1))
        return float(self.v[idx].min()) if len(idx) else float(self.v[i])


class PurePursuit:
    """Rear-axle pure pursuit; look-ahead ld = clip(ld_min + ld_time * v)."""

    def __init__(self, wheelbase, delta_max, ld_min=4.0, ld_time=0.8, ld_max=30.0):
        self.L, self.dmax = wheelbase, delta_max
        self.ld_min, self.ld_time, self.ld_max = ld_min, ld_time, ld_max

    def command(self, path, x_r, y_r, psi, v, s_r):
        ld = min(self.ld_max, max(self.ld_min, self.ld_min + self.ld_time * v))
        tx, ty, _ = path.pose(s_r + ld)
        alpha = _wrap(math.atan2(ty - y_r, tx - x_r) - psi)
        Ld = max(1.0, math.hypot(tx - x_r, ty - y_r))
        d = math.atan2(2.0 * self.L * math.sin(alpha), Ld)
        return max(-self.dmax, min(self.dmax, d))


class Stanley:
    """Front-axle Stanley + curvature feed-forward."""

    def __init__(self, wheelbase, delta_max, k=1.5, v0=1.0):
        self.L, self.dmax, self.k, self.v0 = wheelbase, delta_max, k, v0

    def command(self, path, x_f, y_f, psi, v, s_f, lat_f):
        _, _, hp = path.pose(s_f)
        d = _wrap(hp - psi) + math.atan2(-self.k * lat_f, v + self.v0) + math.atan(self.L * path.curvature(s_f))
        return max(-self.dmax, min(self.dmax, d))


class AccelTracker:
    """Desired acceleration -> throttle / brake (feed-forward + PI on the acceleration error)."""

    def __init__(self, spec, v_ref=20.0, kp=0.15, ki=0.30, i_lim=0.35):
        self.sp, self.v_ref, self.kp, self.ki, self.i_lim = spec, v_ref, kp, ki, i_lim
        self.i = 0.0

    def __call__(self, a_des, a_meas, v, dt):
        err = a_des - a_meas
        if a_des >= -0.05:
            u = self.sp.ff_cruise * (v / self.v_ref) ** 2 + max(0.0, a_des) / self.sp.a_ref_acc + self.kp * err + self.i
            if 0.0 < u < 1.0:
                self.i = max(-self.i_lim, min(self.i_lim, self.i + self.ki * err * dt))
            return max(0.0, min(1.0, u)), 0.0
        u = (-a_des) / self.sp.a_ref_brk - self.kp * err
        return 0.0, max(0.0, min(1.0, u))


class SteerCalibrator:
    """Learns the road-wheel angle per unit steering input from the measured wheel angle."""

    def __init__(self, delta_max0):
        self.k = float(delta_max0)
        self.n = 0

    def update(self, u, delta_meas, v):
        if delta_meas is None or abs(u) < 0.12 or v < 1.0:
            return
        r = delta_meas / u
        if 0.15 < r < 1.3:
            self.n += 1
            self.k += (0.05 if self.n < 200 else 0.01) * (r - self.k)

    def to_input(self, delta):
        return max(-1.0, min(1.0, delta / self.k))


class PlatoonController:
    """The whole platoon's decisions for one control step (mode-agnostic)."""

    def __init__(self, path, specs, step, strategy="baseline", adaptive=True, v_cruise=20.0, a_lat=2.0,
                 comm_delay=0.08, comm_loss=0.05, rate=10.0, seed=42, lateral="pp", blackout=None,
                 fallback=True, outdir=None, ramp=None, ff="pred", speed_mode="train", comp=True,
                 lead_profile=None, fallback_v2=False, hdot_close=None, fallback_v3=False):
        self.path, self.specs, self.step = path, list(specs), step
        self.N = len(self.specs)
        self.a_up = 0.8 * min(sp.a_max for sp in self.specs)          # platoon-feasible acceleration
        self.a_dn = 0.8 * min(-sp.a_min for sp in self.specs)          # platoon-feasible braking
        self.limits = SpeedLimits(path, v_cruise, a_lat=a_lat, a_dec=min(1.5, self.a_dn), a_acc=min(1.0, self.a_up))
        # followers may go up to 25 % faster than the cruise speed to close a gap - but never faster than
        # the curvature (lateral-acceleration) limit of the road ahead
        self.caps = SpeedLimits(path, 1.25 * v_cruise, a_lat=a_lat, a_dec=min(1.5, self.a_dn), a_acc=10.0)
        self.v_cruise = v_cruise
        self.ramp = ramp if ramp is not None else v_cruise / self.a_up
        self.ff = ff
        self.comp = comp                              # CHRONO-6B delay compensation of the V2V input
        # string-stable CACC (ss_cacc.py): every car broadcasts its COMMANDED acceleration, the follower
        # feeds the predecessor's forward (Gamma = e^{-theta s}/(1+hs) for identical cars) and gets no
        # delay compensation - the loop is delay-invariant and extrapolation would break the exact result
        self.ss = (strategy or "").lower() == "sscacc"
        if self.ss:
            self.comp = False
        self.u_last = [0.0] * len(self.specs)
        self.lead_profile = lead_profile              # test hook: f(t, v_target) -> v_target (disturbance)
        self.speed_mode = speed_mode                  # "train": leader respects the curves under EVERY member
        self.net = V2VNetwork(communication_delay=comm_delay, packet_loss_prob=comm_loss, seed=seed)
        self.every = max(1, int(round((1.0 / rate) / step)))
        self.blackout = blackout
        self.fallback = fallback
        self.lateral = lateral
        self.strategy = strategy
        self.front = [sp.front_overhang + sp.wheelbase / 2.0 for sp in self.specs]   # centre -> front bumper
        self.rear = [sp.rear_overhang + sp.wheelbase / 2.0 for sp in self.specs]     # centre -> rear bumper
        self.wb = [sp.wheelbase for sp in self.specs]
        self.gaps = [None] + [AdaptiveGap(step, h_min=self.specs[i].h_min, adaptive=adaptive, hdot_close=hdot_close)
                              for i in range(1, self.N)]
        # upgraded fallback (fallback2.py: hand-back, V2V/sensor cross-check, confirm-before-switch, ACC gap 1.0 s);
        # the collision guard of this file stays the one that runs, so FallbackV2's own guard is off here
        # fallback_v3 (2026-11-29): + R1 fresh agreement clock + R2 sensor-corrected CACC (fallback2.FallbackV3)
        self.fallback_v3 = bool(fallback_v3)
        self.fallback_v2 = bool(fallback_v2) or self.fallback_v3
        _fbcls = F2.FallbackV3 if self.fallback_v3 else F2.FallbackV2
        self.fbv2 = [None] + [_fbcls(D0, guard=False) for _ in range(1, self.N)] if self.fallback_v2 else None
        self._build_followers(seed, outdir)
        self.lat_ctrl = [self._mk_lat(i) for i in range(self.N)]
        self.s = [None] * self.N
        self.s_r = [None] * self.N
        self.s_f = [None] * self.N
        self.seq = [0] * self.N
        self.held, self.last_t = {}, {}
        self.fb_on = [False] * self.N
        self.fb_ok_since = [None] * self.N
        self.fb_blend = [None] * self.N
        self.k = 0
        self.m = {"min_gap": [float("inf")] * self.N, "max_lat": [0.0] * self.N, "sq_err": [0.0] * self.N,
                  "n_err": [0] * self.N, "max_alat": [0.0] * self.N, "collision": False, "t_collision": None,
                  "fb_time": [0.0] * self.N, "max_h": [0.0] * self.N, "dist": 0.0,
                  "guard_time": [0.0] * self.N, "stuck": None}
        self._stuck_t = [0.0] * self.N
        self.last = {}

    def _build_followers(self, seed, outdir):
        self.ctrl = [None] * self.N
        self.rsens = [None] * self.N
        self.trk = [None] * self.N
        self.sacc = [None] * self.N
        self.h_floor_ss = [None] * self.N
        for i in range(1, self.N):
            Lg = self.rear[i - 1] + self.front[i]            # centre-to-centre at zero bumper gap
            if self.ss:
                import ss_cacc
                tf, tp = self.specs[i].tau, self.specs[i - 1].tau
                hf = max(self.specs[i].h_min, ss_cacc.h_floor_for("u", tf, tp))   # proven floor for this pair
                self.h_floor_ss[i] = hf
                self.ctrl[i] = sa.make("sscacc", D0, Lg, self.specs[i].h_min, self.step, outdir,
                                       mode="u", tau=tf, tau_p=tp, h_floor=hf)
            else:
                self.ctrl[i] = sa.make(self.strategy, D0, Lg, self.specs[i].h_min, self.step, outdir)
            self.rsens[i] = rs.RangeSensor(veh_len=Lg, sim_step=self.step, seed=1000 * seed + i)
            self.trk[i] = AF.RangeTracker(self.step)
            self.sacc[i] = AF.SensorACC(D0)
        if self.ss and self.N > 1 and not getattr(self, "_ss_printed", False):
            self._ss_printed = True
            c = self.ctrl[1].ctrl
            print("  [sscacc] string-stable CACC, every car broadcasts its commanded acceleration "
                  f"(kp {c.kp:g}, kd {c.kd:g}, no delay compensation); proven time-gap floor per pair:")
            print("           " + "   ".join(f"{self.specs[k - 1].kind}->{self.specs[k].kind} {self.h_floor_ss[k]:.2f} s"
                                             for k in range(1, self.N)))

    def _mk_lat(self, i):
        sp = self.specs[i]
        if self.lateral == "stanley":
            return Stanley(self.wb[i], sp.delta_max)
        return PurePursuit(self.wb[i], sp.delta_max)

    def set_geometry(self, i, front_off, rear_off, wheelbase):
        """Chrono: measured centre->bumper distances and wheelbase for vehicle i.
        Call rebuild_followers() once after setting all vehicles (gap offsets change)."""
        self.front[i], self.rear[i], self.wb[i] = float(front_off), float(rear_off), float(wheelbase)
        self.lat_ctrl[i] = self._mk_lat(i)

    def rebuild_followers(self, seed=42, outdir=None):
        self._build_followers(seed, outdir)

    # ------------------------------------------------------------------ helpers
    def _unwrap(self, i, s_new, attr):
        cur = getattr(self, attr)
        prev = cur[i]
        if prev is None or not self.path.closed:
            cur[i] = s_new
            return s_new
        L = self.path.length
        d = (s_new - prev % L + L / 2) % L - L / 2
        cur[i] = prev + d
        return cur[i]

    def _leader_target(self, t, s0, v0):
        sched = 0.0 if t < 1.0 else (self.v_cruise * min(1.0, (t - 1.0) / self.ramp))
        horizon = 10.0 + 2.5 * max(v0, 3.0)
        vt = min(sched, self.limits.preview(s0, horizon))
        if self.speed_mode == "train" and all(x is not None for x in self.s[1:]):
            # the platoon moves like a train: no member is pulled faster than its own curve allows
            # (5 % below the tightest member's limit, so followers keep headroom to close their gaps)
            vt = min(vt, 0.95 * min(self.caps.preview(self.s[i], 10.0) for i in range(1, self.N)))
        if self.lead_profile is not None:
            vt = float(self.lead_profile(t, vt))
        return vt

    # ------------------------------------------------------------------ one step
    def step_control(self, t, meas):
        """meas[i] = dict(x, y, psi, v, a, xr, yr, xf, yf) (centre, rear axle, front axle).
        Returns [(a_des, delta)] and updates metrics."""
        N, P = self.N, self.path
        for i in range(N):
            m = meas[i]
            s_c, lat = P.project(m["x"], m["y"], s_hint=None if self.s[i] is None else self.s[i])
            self._unwrap(i, s_c, "s")
            sr, _ = P.project(m["xr"], m["yr"], s_hint=None if self.s_r[i] is None else self.s_r[i])
            self._unwrap(i, sr, "s_r")
            sf, latf = P.project(m["xf"], m["yf"], s_hint=None if self.s_f[i] is None else self.s_f[i])
            self._unwrap(i, sf, "s_f")
            m["lat"], m["lat_f"] = lat, latf
        if not hasattr(self, "s0_start"):
            self.s0_start = self.s[0]
        dark =self.blackout is not None and self.blackout[0] <= t < self.blackout[0] + self.blackout[1]
        if self.k % self.every == 0 and not dark:
            for i in range(N):
                acc_field = self.u_last[i] if self.ss else meas[i]["a"]      # sscacc: commanded accel
                self.net.broadcast(V2VMessage(sender_id=i + 1, sequence_number=self.seq[i], sim_time=t,
                                              x=self.s[i], velocity=meas[i]["v"], acceleration=acc_field), t)
                self.seq[i] += 1
        for sid in range(1, N + 1):
            msg = self.net.receive(sid, t)
            if msg is not None and self.last_t.get(sid) != msg.sim_time:
                self.last_t[sid] = msg.sim_time
                self.held[sid] = msg
        out = []
        info = []
        for i in range(N):
            sp, m = self.specs[i], meas[i]
            v, a = m["v"], m["a"]
            mode, h, age = "lead", None, None
            if i == 0:
                vt = self._leader_target(t, self.s[0], v)
                a_des = max(-self.a_dn, min(self.a_up, KP_V * (vt - v)))
            else:
                pm = self.held.get(i)
                if self.fallback_v3 and self.fbv2[i].corr and pm is not None:   # R2: corrected gap, V2V v / a kept
                    pm = F2.shift_x(pm, -self.fbv2[i].bias)
                lm = pm if self.ff == "pred" else self.held.get(1)
                if self.comp:
                    pm, lm = compensate(pm, t), compensate(lm, t)
                age = (t - pm.sim_time) if pm is not None else 9.9
                h = self.gaps[i].update(min(age, 5.0))
                a_des = self.ctrl[i].accel(self.s[i], v, a, pm, lm, t, h) if pm is not None else -1.0
                mode = "CACC"
                rd = self.rsens[i].measure(self.s[i], self.s[i - 1], t)       # along-road range to the car ahead
                trk = self.trk[i].update(rd, t)
                if self.fallback and self.fallback_v2:
                    raw = self.held.get(i)
                    pr = F2.predict(raw, t)
                    Lg = self.rear[i - 1] + self.front[i]
                    pred = (pr[0] - self.s[i] - Lg, pr[1] - v) if pr is not None else None
                    h_keep = sa.h_used(self.ctrl[i], h) if h is not None else H0
                    was = self.fbv2[i].on
                    a_des, mode = self.fbv2[i].step(t, self.step, min(age, 9.9), a_des, v, trk, h_keep, pred)
                    self.fb_on[i], self.fb_blend[i] = self.fbv2[i].on, self.fbv2[i].blend_from
                    if self.fb_on[i] and t > 2.0:
                        self.m["fb_time"][i] += self.step
                    if self.fb_on[i] and not was:
                        self.m.setdefault("fb_switches", [0] * self.N)[i] += 1
                elif self.fallback:
                    if not self.fb_on[i]:
                        if age > FB_ON:
                            self.fb_on[i], self.fb_ok_since[i], self.fb_blend[i] = True, None, None
                    elif age < FB_OFF:
                        if self.fb_ok_since[i] is None:
                            self.fb_ok_since[i] = t
                        elif t - self.fb_ok_since[i] >= FB_HOLD:
                            self.fb_on[i], self.fb_blend[i] = False, t
                    else:
                        self.fb_ok_since[i] = None
                    a_acc = self.sacc[i].command(v, trk, max(ACC_H0, h))
                    if self.fb_on[i]:
                        a_des, mode = a_acc, "ACC"
                        if t > 2.0:                       # ignore the start-up (no message received yet)
                            self.m["fb_time"][i] += self.step
                    elif self.fb_blend[i] is not None and t - self.fb_blend[i] < FB_BLEND:
                        w = (t - self.fb_blend[i]) / FB_BLEND
                        a_des = min(w * a_des + (1.0 - w) * a_acc, a_des)
                horizon = 10.0 + 2.5 * max(v, 3.0)
                a_cap = KP_V * (self.caps.preview(self.s[i], horizon) - v)          # curve speed cap
                a_g = self._guard(trk)
                if a_g is not None and a_g < a_des:
                    a_des, mode = a_g, mode + "+guard"
                    if t > 2.0:
                        self.m["guard_time"][i] += self.step
                if a_cap < a_des:
                    a_des, mode = a_cap, mode + "+curve"
                a_des = max(sp.a_min, min(sp.a_max, a_des))
                h = sa.h_used(self.ctrl[i], h)              # the gap the controller really keeps (sscacc)
                self.m["max_h"][i] = max(self.m["max_h"][i], h)
            # lateral
            lc = self.lat_ctrl[i]
            if isinstance(lc, Stanley):
                delta = lc.command(P, m["xf"], m["yf"], m["psi"], v, self.s_f[i], m["lat_f"])
            else:
                delta = lc.command(P, m["xr"], m["yr"], m["psi"], v, self.s_r[i])
            out.append((a_des, delta))
            self.u_last[i] = a_des
            self._check_stuck(i, t, a_des, v)
            info.append({"mode": mode, "h": h, "age": age, "lat": m["lat"]})
        self._metrics(t, meas, info)
        self.k += 1
        self.last = {"info": info}
        return out

    def _guard(self, trk):
        """Lowest acceleration the collision guard allows (None = no limit). trk = (gap, gap rate, since)."""
        d, vrel, since = trk
        if d is None or since > 0.6:
            return None
        lim = None
        closing = -vrel
        if closing > 0.05:
            need = closing * closing / (2.0 * max(0.2, d - GUARD_MARGIN))
            if need > GUARD_MIN_NEED:
                lim = -need - 0.3
        if d < GUARD_GAP:                       # close: never accelerate, and stop any creeping towards it
            lim = 0.0 if lim is None else min(lim, 0.0)
            if closing > 0.01:
                lim = min(lim, -0.5 - closing * closing / (2.0 * max(0.2, d - GUARD_MARGIN)))
            if d < GUARD_MARGIN and closing > 0.0:
                lim = -4.0                      # last resort: full braking
        return lim

    def _check_stuck(self, i, t, a_des, v):
        if self.m["stuck"] is not None or t < 2.0:
            return
        g = self.gaps_now()[i] if i > 0 else None
        room = g is None or g > STUCK_ROOM
        if a_des > STUCK_A and v < STUCK_V and room:
            self._stuck_t[i] += self.step
            if self._stuck_t[i] > STUCK_T:
                self.m["stuck"] = (i, round(t, 2))
        else:
            self._stuck_t[i] = 0.0

    def gaps_now(self):
        """Bumper-to-bumper gap ahead of each vehicle along the road (None for the leader)."""
        return [None] + [(self.s[i - 1] - self.rear[i - 1]) - (self.s[i] + self.front[i]) for i in range(1, self.N)]

    def _metrics(self, t, meas, info):
        g = self.gaps_now()
        M = self.m
        for i in range(self.N):
            M["max_lat"][i] = max(M["max_lat"][i], abs(meas[i]["lat"]))
            al = meas[i]["v"] ** 2 * abs(self.path.curvature(self.s[i]))
            M["max_alat"][i] = max(M["max_alat"][i], al)
            if i > 0 and t > 2.0:
                M["min_gap"][i] = min(M["min_gap"][i], g[i])
                if g[i] < 0.3 and not M["collision"]:
                    M["collision"], M["t_collision"] = True, t
                hh = info[i]["h"] or self.specs[i].h_min
                e = g[i] - (D0 + hh * meas[i]["v"])
                if t > 15.0:
                    M["sq_err"][i] += e * e
                    M["n_err"][i] += 1
        M["dist"] = self.s[0] - (self.s0_start if hasattr(self, "s0_start") else 0.0)

    def summary(self):
        M = self.m
        rms = [math.sqrt(M["sq_err"][i] / M["n_err"][i]) if M["n_err"][i] else None for i in range(self.N)]
        return {"collision": M["collision"], "t_collision": M["t_collision"],
                "min_gap_m": [None if i == 0 else round(M["min_gap"][i], 2) for i in range(self.N)],
                "max_lat_err_m": [round(x, 3) for x in M["max_lat"]],
                "rms_spacing_err_m": [None if r is None else round(r, 3) for r in rms],
                "max_lat_acc": [round(x, 2) for x in M["max_alat"]],
                "max_h_s": [None if i == 0 else round(M["max_h"][i], 2) for i in range(self.N)],
                "acc_fallback_s": [round(x, 2) for x in M["fb_time"]],
                "guard_s": [round(x, 2) for x in M["guard_time"]],
                "stuck": M["stuck"],
                "distance_m": round(M["dist"], 1)}
