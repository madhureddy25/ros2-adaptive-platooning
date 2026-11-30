"""
sscacc.py - the string-stable CACC of the simulation (ss_cacc.SSCACC; strategies sscacc / sscacc_u / sscacc_u2).

Port of original_sim_code/ss_cacc.py. Control law (Ploeg-type, one-vehicle look-ahead):
    h du/dt + u = kp e + kd de + ff
    e  = x_pred - x - L - d0 - h v           (V2V position of the car ahead, NOT delay-compensated)
    de = v_pred - v - h a                    (own measured acceleration)
    ff = the acceleration field of the predecessor's message
Proven (PLATOON-X_String_Stability.md, Theorem 3, linear model, constant h):
    mode "u" (predecessor broadcasts its COMMANDED acceleration): ||Gamma||_inf <= 1 for every h > 0, every delay
             and every actuator lag, for identical vehicles
    mode "a" (MEASURED acceleration broadcast): ||Gamma||_inf <= 1 iff h >= h_min(tau)  (stability.h_min_ss)
Time-varying h (Theorem 4): requested changes are followed at <= hdot (0.01 s/s); with hdot_open = 0.2 (R3,
'sscacc_u2') the gap opens at 0.2 s/s and still closes at 0.01 s/s (certificate 1.0049 / 1.0056).
Mode "u" checks that the predecessor does what it commands (shortfall > ff_mismatch for > 1 s -> positive feed-forward
limited to what it achieves).

Rover notes:
  * mode "u" needs every rover to put its COMMANDED acceleration (a_des) in the V2V acceleration field;
    mode "a" uses the measured one and needs the actuator lag tau from test T1 (h_floor = h_min(tau)).
  * scale-dependent limits are parameters (a_min / a_max, a_sane, ff_mismatch); SSCACCConfig.rover() has starting
    values. The time logic is the simulation's: dt from the call times, capped at dt_max; a gap of more than
    reentry_s between calls restarts the law bumplessly.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Optional

from . import stability

HDOT_SLOW, HDOT_STEP, STEP_JUMP = 0.01, 0.20, 0.25
REENTRY_S = 0.25
STALE_ON, STALE_OFF = 0.50, 0.25
FF_MISMATCH_T, FF_CLEAR_T = 1.0, 1.0


@dataclass(frozen=True)
class SSCACCConfig:
    kp: float = 0.4
    kd: float = 1.5
    mode: str = "a"
    tau: float = 0.41            # own actuator lag (s): sets h_floor in mode "a" (identify it: test T1)
    tau_p: Optional[float] = None
    h_floor: Optional[float] = None   # None -> stability.h_min_ss(tau, mode, tau_p)
    hdot: float = HDOT_SLOW
    hdot_open: Optional[float] = None  # 0.2 = 'sscacc_u2' (R3)
    a_min: float = -4.0
    a_max: float = 3.0
    a_sane: float = 8.0          # |measured acceleration| above this is clipped (sensor spikes)
    ff_mismatch: float = 0.5     # m/s^2 predecessor shortfall that counts as "not tracking" (mode "u")
    step: float = 2e-3           # nominal period used at (re)start
    dt_max: float = 0.1          # longest dt integrated in one call

    @staticmethod
    def sim(**kw) -> "SSCACCConfig":
        return replace(SSCACCConfig(), **kw)

    @staticmethod
    def rover(**kw) -> "SSCACCConfig":
        """Starting values for the rovers (10 Hz loop, a_min -0.6 m/s^2): accelerations scaled by 0.15, the gap
        opens fast / closes slowly as in 'sscacc_u2', commanded-acceleration feed-forward (mode "u")."""
        base = replace(SSCACCConfig(), mode="u", tau=0.25, hdot_open=0.2, a_min=-0.60, a_max=0.30, a_sane=1.2,
                       ff_mismatch=0.075, step=0.1, dt_max=0.25)
        return replace(base, **kw)


def _sane(a, lim):
    try:
        a = float(a)
    except (TypeError, ValueError):
        return 0.0
    if a != a:
        return 0.0
    return max(-lim, min(lim, a))


class SSCACC:
    """Strategy interface of strategies.py: compute(ego, pmsg, lmsg, now, h, dt) -> desired acceleration."""

    def __init__(self, d0: float, L: float, cfg: Optional[SSCACCConfig] = None) -> None:
        c = cfg or SSCACCConfig.sim()
        self.cfg = c
        self.d0, self.L = float(d0), float(L)
        self.kp, self.kd = float(c.kp), float(c.kd)
        self.mode = c.mode if c.mode in ("a", "u") else "a"
        self.tau, self.tau_p = float(c.tau), c.tau_p
        hf = c.h_floor if c.h_floor is not None else stability.h_min_ss(self.tau, self.mode, self.tau_p,
                                                                       self.kp, self.kd)
        self.h_floor = max(0.05, float(hf))
        self.hdot = float(c.hdot)
        self.hdot_open = None if c.hdot_open is None else float(c.hdot_open)
        self.a_min, self.a_max = c.a_min, c.a_max
        self.u = 0.0
        self.h = None
        self.last_h = self.h_floor
        self._req = None
        self._fast = False
        self._stale = False
        self.t_prev = None
        self._pp = None
        self.a_p_est = None
        self.a_p_exp = None
        self._mis_t = self._ok_t = 0.0
        self.distrust = False

    def reset(self):
        self.t_prev = None

    def _track_h(self, req, dt, restart):
        req = max(self.h_floor, req)
        if restart or self.h is None:
            self.h, self._req, self._fast = req, req, False
            return self.h
        if abs(req - self._req) > STEP_JUMP:
            self._fast = True
        self._req = req
        rate = HDOT_STEP if self._fast else self.hdot
        d = req - self.h
        if self.hdot_open is not None and d > 0.0 and not self._fast:
            rate = max(rate, self.hdot_open)
        if rate <= 0.0:
            self.h = req
        else:
            self.h += max(-rate * dt, min(rate * dt, d))
        if abs(req - self.h) < 1e-4:
            self._fast = False
        return self.h

    def _check_predecessor(self, pmsg, u_p, dt):
        st = getattr(pmsg, "sim_time", None)
        if st is not None and (self._pp is None or st > self._pp[0] + 1e-9):
            if self._pp is not None and 0.02 <= st - self._pp[0] <= 1.0:
                dtp = st - self._pp[0]
                a_new = (float(pmsg.velocity) - self._pp[1]) / dtp
                self.a_p_est = a_new if self.a_p_est is None else self.a_p_est + 0.5 * (a_new - self.a_p_est)
                tp = self.tau_p if self.tau_p else self.tau
                self.a_p_exp = (u_p if self.a_p_exp is None
                                else self.a_p_exp + min(1.0, dtp / max(tp, 1e-3)) * (u_p - self.a_p_exp))
            self._pp = (st, float(pmsg.velocity))
        if self.a_p_est is None or self.a_p_exp is None:
            return u_p
        if self.a_p_exp - self.a_p_est > self.cfg.ff_mismatch:
            self._mis_t += dt
            self._ok_t = 0.0
        else:
            self._ok_t += dt
        if self._mis_t > FF_MISMATCH_T:
            self.distrust = True
        if self._ok_t > FF_CLEAR_T:
            self._mis_t, self.distrust = 0.0, False
        return min(u_p, self.a_p_est) if self.distrust else u_p

    def compute(self, ego, pmsg, lmsg, now, h, dt=None):
        """ego: EgoState (x, v, a); pmsg: predecessor's held message (lmsg unused); h: requested time gap."""
        c = self.cfg
        t = now
        if pmsg is None:
            self.t_prev = None
            return 0.0
        a_meas = _sane(ego.a, c.a_sane)
        a_ff = _sane(pmsg.acceleration, c.a_sane)
        restart = self.t_prev is None or (t - self.t_prev) > REENTRY_S or t < self.t_prev
        age = t - getattr(pmsg, "sim_time", t)
        if age > STALE_ON:
            self._stale = True
        elif self._stale and age < STALE_OFF:
            self._stale, restart = False, True
        if restart:
            dt_ = c.step
        elif t > self.t_prev:
            dt_ = min(c.dt_max, t - self.t_prev)
        elif t == 0.0:
            dt_ = c.step
        else:
            dt_ = 0.0
        self.t_prev = t
        if restart:
            self.u = max(self.a_min, min(self.a_max, a_meas))
        req = float(h) if h else self.h_floor
        hh = self._track_h(req, dt_, restart)
        self.last_h = hh
        if self.mode == "u":
            a_ff = self._check_predecessor(pmsg, a_ff, dt_)
        v = float(ego.v)
        e = (pmsg.x - ego.x - self.L) - (self.d0 + hh * v)
        de = pmsg.velocity - v - hh * a_meas
        self.u += dt_ / hh * (-self.u + self.kp * e + self.kd * de + a_ff)
        self.u = max(self.a_min, min(self.a_max, self.u))
        return self.u
