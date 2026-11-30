"""
fallback_v3.py - the refined CACC <-> ACC switching of the simulation ('+acc3', fallback2.FallbackV3) for the rovers.

Port of original_sim_code/fallback2.py (FallbackV2 / FallbackV3). The rules are unchanged; every threshold is a field
of FallbackConfig so it can be scaled to the rovers. FallbackConfig.sim() holds exactly the simulation values
(tests/test_equivalence_v3.py checks the port step by step against fallback2.py); FallbackConfig.rover() holds
STARTING values for the rovers (time values unchanged, distances / speeds / accelerations scaled) that must be
confirmed on the bench (PLATOON-X_Rover_Test_Kit.md).

Rules (all from the simulation):
  U1  hand back once the predecessor age stayed < fb_off (0.40 s) for fb_hold (0.5 s); bumpless blend over fb_blend
      (never less braking than CACC asks); ACC time gap = max(acc_h0 = 1.0 s, the gap the follower keeps)
  U2  cross-check: the V2V picture (predecessor message extrapolated to now) against the LiDAR; a clear-gap difference
      above xc_gap + xc_rel*gap or a relative-speed difference above xc_vel for xc_t -> ACC at once; hand back only
      after xc_clear of agreement
  U3  confirm before switching: age > fb_hard -> ACC; age > fb_on -> ACC only if the gap closes faster than fb_close
      (or the LiDAR has no target)
  U6  collision guard on the LiDAR (never accelerate towards a close car, brake at least hard enough to stop the
      closing before contact); inactive in normal following
  R1  (V3) only a disagreement seen on FRESH data (age < fb_off) restarts the agreement clock
  R2  (V3) sensor-corrected CACC: a fresh position-only disagreement in the dangerous direction (V2V claims MORE gap
      than the LiDAR) does not drop to ACC; the follower keeps CACC with the V2V speed / acceleration feed-forward and
      removes the position bias (spaces on the smaller gap). The caller shifts the predecessor message by -bias BEFORE
      the law runs (FollowerController does this).

Use (one per follower, every control cycle):
    fb = FallbackV3(SensorACC(...), FallbackConfig.rover(), a_min=-0.6)
    pmsg_for_law = shift_x(pmsg, -fb.bias) if fb.corr else pmsg          # before the law
    a, mode = fb.step(now, dt, age, a_law, v_ego, track, h_gap, predict_gap(pmsg_raw, ego, now))
    mode in CACC / ACC / BLEND, with "+corr" and "+guard" appended when those act
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Optional, Tuple

from .messages import V2VMessage

Track = Tuple[Optional[float], float, float]


@dataclass(frozen=True)
class FallbackConfig:
    # switching (time values: identical in simulation and on the rovers)
    fb_on: float = 0.50          # s   silence after which a closing gap triggers ACC at once
    fb_hard: float = 1.00        # s   silence after which ACC is taken regardless
    fb_off: float = 0.40         # s   the age must stay below this ...
    fb_hold: float = 0.50        # s   ... for this long before handing back
    fb_blend: float = 0.50       # s   bumpless hand-back
    acc_h0: float = 1.00         # s   ACC time-gap floor (string stable for lags up to 0.49 s, see stability.py)
    xc_t: float = 0.20           # s   disagreement needed to switch
    xc_clear: float = 1.00       # s   agreement needed to hand back
    bias_tau: float = 1.00       # s   R2: the bias follows slow drift with this time constant
    sensor_lost: float = 0.60    # s   a LiDAR track older than this is not used (= SensorACC lost_grace)
    # scale-dependent values
    fb_close: float = 0.50       # m/s closing speed on the LiDAR that counts as "closing"
    xc_gap: float = 1.50         # m   cross-check gap tolerance ...
    xc_rel: float = 0.05         # -   ... plus this fraction of the gap
    xc_vel: float = 1.50         # m/s cross-check relative-speed tolerance
    g_margin: float = 1.00       # m   guard: keep this much clear gap
    g_room_min: float = 0.20     # m   guard: smallest room used in the stopping-deceleration estimate
    g_gap: float = 3.00          # m   guard: closer than this -> never accelerate
    g_min_need: float = 0.50     # m/s^2 guard acts only if the needed deceleration exceeds this
    g_need_extra: float = 0.30   # m/s^2 margin added to the needed deceleration
    g_close_extra: float = 0.50  # m/s^2 extra braking when closing inside g_gap
    g_contact_decel: float = -4.0  # m/s^2 braking when closing inside g_margin
    g_closing_eps: float = 0.05  # m/s closing speed below which the stopping estimate is not used
    g_close_eps: float = 0.01    # m/s closing speed that counts inside g_gap

    @staticmethod
    def sim() -> "FallbackConfig":
        """Exactly the simulation values (fallback2.py)."""
        return FallbackConfig()

    @staticmethod
    def rover() -> "FallbackConfig":
        """STARTING values for the UGV rovers (~0.2 m/s, 1.0 m gaps, a_min -0.6 m/s^2). Time values unchanged.
        Distances: the guard uses the P4 LiDAR thresholds (stop 0.35 m, caution 0.65 m); the cross-check tolerance
        covers odometry drift of the V2V positions (~1-2 % of the distance driven) and 1 cm LiDAR noise.
        Accelerations scaled by 0.15 (= -0.6 / -4.0). Confirm with tests T3-T6 of PLATOON-X_Rover_Test_Kit.md."""
        return replace(FallbackConfig(), fb_close=0.05, xc_gap=0.25, xc_rel=0.05, xc_vel=0.10, g_margin=0.35,
                       g_room_min=0.05, g_gap=0.65, g_min_need=0.075, g_need_extra=0.045, g_close_extra=0.075,
                       g_contact_decel=-0.60, g_closing_eps=0.01, g_close_eps=0.005)


def predict(msg: Optional[V2VMessage], now: float):
    """Predecessor state extrapolated to now from its message (same maths as the delay compensation)."""
    if msg is None:
        return None
    age = max(0.0, now - msg.sim_time)
    return (msg.x + msg.velocity * age + 0.5 * msg.acceleration * age * age,
            msg.velocity + msg.acceleration * age)


def predict_gap(msg: Optional[V2VMessage], ego_x: float, ego_v: float, now: float, vehicle_length: float = 0.0):
    """(clear gap, relative speed) of the car ahead according to its V2V message, or None."""
    pr = predict(msg, now)
    if pr is None:
        return None
    return pr[0] - ego_x - vehicle_length, pr[1] - ego_v


def shift_x(msg: Optional[V2VMessage], dx: float) -> Optional[V2VMessage]:
    """Copy of a V2V message with its position moved by dx (R2: remove the bias seen by the LiDAR)."""
    if msg is None:
        return None
    return V2VMessage(msg.sender_id, msg.sequence_number, msg.sim_time, msg.x + dx, msg.velocity, msg.acceleration)


def guard_limit(trk: Track, cfg: FallbackConfig):
    """Lowest acceleration the collision guard allows (None = no limit); trk = (gap, gap rate, since)."""
    d, vrel, since = trk
    if d is None or since > cfg.sensor_lost:
        return None
    lim = None
    closing = -vrel
    room = max(cfg.g_room_min, d - cfg.g_margin)
    need = closing * closing / (2.0 * room)
    if closing > cfg.g_closing_eps and need > cfg.g_min_need:
        lim = -need - cfg.g_need_extra
    if d < cfg.g_gap:
        lim = 0.0 if lim is None else min(lim, 0.0)
        if closing > cfg.g_close_eps:
            lim = min(lim, -cfg.g_close_extra - need)
        if d < cfg.g_margin and closing > 0.0:
            lim = cfg.g_contact_decel
    return lim


class FallbackV3:
    """'+acc3' switching. fresh_clock=False, pos_correct=False gives '+acc2' (FallbackV2)."""

    CACC, ACC, BLEND = "CACC", "ACC", "BLEND"

    def __init__(self, sensor_acc, cfg: Optional[FallbackConfig] = None, guard: bool = True, a_min: float = -4.0,
                 fresh_clock: bool = True, pos_correct: bool = True) -> None:
        self.sacc = sensor_acc
        self.cfg = cfg or FallbackConfig.sim()
        self.guard = guard
        self.a_min = a_min
        self.fresh_clock = bool(fresh_clock)
        self.pos_correct = bool(pos_correct)
        self.corr = False
        self.bias = 0.0
        self.pos_t = 0.0
        self.clr_t = 0.0
        self.corr_events = 0
        self.on = False
        self.ok_since: Optional[float] = None
        self.blend_from: Optional[float] = None
        self.bad_t = 0.0
        self.good_t = 99.0
        self.switches = 0
        self.xc_triggers = 0
        self.guard_steps = 0
        self.last = {}

    def _corr_update(self, dt, fv, diff, tol):
        c = self.cfg
        if not fv:
            self.pos_t = 0.0
            return
        resid = diff - (self.bias if self.corr else 0.0)
        self.pos_t = self.pos_t + dt if resid > tol else 0.0
        if self.pos_t > c.xc_t:
            if not self.corr:
                self.corr_events += 1
            self.corr, self.bias, self.pos_t, self.clr_t = True, max(0.0, diff), 0.0, 0.0
            return
        if self.corr:
            self.bias += min(1.0, dt / c.bias_tau) * (max(0.0, diff) - self.bias)
            self.clr_t = self.clr_t + dt if diff < tol else 0.0
            if self.clr_t >= c.xc_clear:
                self.corr, self.bias, self.clr_t = False, 0.0, 0.0

    def step(self, t: float, dt: float, age: float, a_cacc: float, v_ego: float, trk: Track, h_gap: float,
             pred_msg=None):
        """age: predecessor information age (s); pred_msg: (clear gap, relative speed) from V2V, or None."""
        c = self.cfg
        d, rate, since = trk
        valid = d is not None and since <= c.sensor_lost
        fresh = age < c.fb_off
        bad = False
        if valid and pred_msg is not None:
            gap_v2v, vrel_v2v = pred_msg
            tol = c.xc_gap + c.xc_rel * abs(d)
            vel_bad = abs(vrel_v2v - rate) > c.xc_vel
            if self.pos_correct:
                self._corr_update(dt, fresh and not vel_bad, gap_v2v - d, tol)
                resid = gap_v2v - d - (self.bias if self.corr else 0.0)
                bad = vel_bad or (abs(resid) > tol and not fresh)
            else:
                bad = (abs(gap_v2v - d) > tol) or vel_bad
        elif self.pos_correct:
            self.pos_t = 0.0
        if bad:
            self.bad_t += dt
            if not self.fresh_clock or fresh:
                self.good_t = 0.0
        else:
            self.bad_t = 0.0
            self.good_t += dt
        if not self.on:
            closing = (rate < -c.fb_close) if valid else True
            trig_age = age > c.fb_hard or (age > c.fb_on and closing)
            trig_xc = self.bad_t > c.xc_t
            if trig_age or trig_xc:
                self.on, self.ok_since, self.blend_from = True, None, None
                self.switches += 1
                if trig_xc and not trig_age:
                    self.xc_triggers += 1
        else:
            if age < c.fb_off and self.good_t >= c.xc_clear:
                if self.ok_since is None:
                    self.ok_since = t
                elif t - self.ok_since >= c.fb_hold:
                    self.on, self.blend_from = False, t
            else:
                self.ok_since = None
        a_acc = self.sacc.command(v_ego, trk, max(c.acc_h0, h_gap))
        if self.on:
            a, mode = a_acc, self.ACC
        elif self.blend_from is not None and t - self.blend_from < c.fb_blend:
            w = (t - self.blend_from) / c.fb_blend
            a, mode = min(w * a_cacc + (1.0 - w) * a_acc, a_cacc), self.BLEND
        else:
            a, mode = a_cacc, self.CACC
        if self.corr and not self.on:
            mode += "+corr"
        if self.guard:
            lim = guard_limit(trk, c)
            if lim is not None and lim < a:
                a = max(self.a_min, lim)
                mode += "+guard"
                self.guard_steps += 1
        if not math.isfinite(a):
            a = self.a_min
        self.last = dict(bad=bad, bad_t=self.bad_t, good_t=self.good_t, a_acc=a_acc, corr=self.corr, bias=self.bias)
        return a, mode
