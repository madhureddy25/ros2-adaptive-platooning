# -*- coding: utf-8 -*-
"""
ss_cacc.py  --  string-stable CACC for PLATOON-X (ADDITIVE). Every scenario: --strategy sscacc.

Control law (Ploeg-type, one-vehicle look-ahead):
    h * du/dt + u = kp * e + kd * de + ff
    e  = x_{i-1}(t-theta) - x_i - L - d0 - h * v_i          spacing error (V2V position of the car ahead)
    de = v_{i-1}(t-theta) - v_i - h * a_i                    its derivative (own acceleration measured)
    ff = the acceleration field of the predecessor's V2V message
Proven in PLATOON-X_String_Stability.md (Theorem 3; linear model, constant h, constant delay theta):
    mode "u"  the predecessor broadcasts its COMMANDED acceleration:
              identical vehicles -> Gamma(s) = e^{-theta s} / (1 + h s), ||Gamma||_inf <= 1 for EVERY h > 0,
              every delay theta and every actuator lag tau (the Phase-2 platoon: identical HMMWVs).
    mode "a"  the predecessor broadcasts its MEASURED acceleration (what the Phase-1 scenarios send):
              ||Gamma||_inf <= 1  iff  h >= h_min(tau_i)   (0.835 s for tau 0.41 s with kp 0.4, kd 1.5).
Design choices (all in the report):
  * kd = 1.5 (the frozen CACC uses 0.7): with measured-acceleration feed-forward the floor h_min drops
    from 1.36 s (kd 0.7) to 0.835 s (kd 1.5) for the slowest identified Chrono lag (0.41 s).
  * the controller never runs below h_floor, so a scenario's own time gap can only RAISE h.
  * h may change while driving (adaptive time gap, join manoeuvres). String stability is proven for a
    constant h only; slow changes keep the measured gain <= 1 in simulation (<= 0.01 s/s), the CHRONO-6
    rate (0.2 s/s) does not at very slow disturbances. So: small/ramped changes of the requested h are
    followed at <= HDOT_SLOW (0.01 s/s); a STEP of more than 0.25 s (a manoeuvre, e.g. 12B gap opening)
    is followed at the CHRONO-6 rate 0.2 s/s.
  * no delay compensation: the loop is delay-invariant; extrapolating the packet would break that.
    The price: the follower keeps v * information-age (about 2.6 m at 20 m/s) MORE gap than d0 + h v.
  * commanded-acceleration feed-forward trusts that the predecessor does what it commands. If it does not
    (stuck/failed drive, a vehicle model without a powertrain, an over-optimistic a_max) the follower would
    keep accelerating into it - this happened in a Chrono run on 2026-11-28 (a vehicle built without a working
    powertrain stood still while broadcasting +2 m/s^2; the car behind crept into it). Mode "u" therefore
    watches the predecessor: the
    acceleration it SHOULD reach (its command through its lag tau_p) is compared with the acceleration it
    DOES reach (from the speeds in its own packets). A shortfall above FF_MISMATCH for longer than
    FF_MISMATCH_T marks the predecessor as not tracking, and the positive feed-forward is then limited to
    what it actually achieves, until it agrees again for FF_CLEAR_T. This can only lower the feed-forward;
    with healthy vehicles (kinematic twin) it never triggers, so Theorem 3 is unaffected.
Environment overrides: PLATOONX_SS_MODE (a|u), PLATOONX_SS_TAU, PLATOONX_SS_KP, PLATOONX_SS_KD,
PLATOONX_SS_HDOT (0 = follow the requested h immediately), PLATOONX_SS_HDOT_OPEN.
R3 (2026-11-29, option, default off): hdot_open = 0.2 opens the gap at the CHRONO-6 law's rate and keeps closing at
HDOT_SLOW. Under the default, a gap request that RAMPS (the CHRONO-6 law moves h at 0.2 s/s) is followed at 0.01 s/s, so
on a high-delay link sscacc_u kept 0.92 s while the law asked for 1.20 s (Chrono, 100 runs). Theorem 4: the closing rate
sets the bound (PLATOON-X_String_Stability.md section 5.3), certificate for closing 0.01 / opening 0.2 s/s in section 5.2.
Used by the controller 'sscacc_u2' (chrono_six_adaptive, chrono_multistrategy, chrono_envelope_study, montecarlo).
"""
from __future__ import annotations

import os

KP, KD = 0.4, 1.5
A_MIN, A_MAX = -4.0, 3.0              # same actuator limits as the frozen CACC
TAU_DEFAULT = 0.41                    # slower of the two lags identified from chrono_4b_timeseries.csv
HDOT_SLOW, HDOT_STEP, STEP_JUMP = 0.01, 0.20, 0.25
REENTRY_S = 0.25                      # no call for this long (e.g. ACC fallback active) -> bumpless restart
STALE_ON, STALE_OFF = 0.50, 0.25      # packet age (s): V2V counted dark / fresh again (same as FB_ON/FB_OFF)
FF_MISMATCH, FF_MISMATCH_T, FF_CLEAR_T = 0.5, 1.0, 1.0   # m/s^2, s, s  (predecessor tracking check, mode "u")

_FLOOR_CACHE = {}


def _env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except (TypeError, ValueError):
        return float(default)


def _sane(a, lim=8.0):
    """Measured accelerations from a physics engine can spike (contact start-up) or be NaN: a car
    cannot exceed about +-8 m/s^2, so anything outside is clipped (no effect in normal driving)."""
    try:
        a = float(a)
    except (TypeError, ValueError):
        return 0.0
    if a != a:
        return 0.0
    return max(-lim, min(lim, a))


def h_floor_for(mode, tau, tau_p=None, kp=KP, kd=KD):
    """Exact minimum time gap for ||Gamma||_inf <= 1 (string_stability.h_min_ss), cached."""
    key = (mode, round(tau, 4), None if tau_p is None else round(tau_p, 4), kp, kd)
    if key not in _FLOOR_CACHE:
        try:
            import string_stability as SS
            _FLOOR_CACHE[key] = SS.h_min_ss(tau, mode, tau_p, kp=kp, kd=kd)
        except Exception:                                   # numpy missing: conservative table value
            _FLOOR_CACHE[key] = 0.835 if mode == "a" else 0.6
    return _FLOOR_CACHE[key]


class SSCACC:
    def __init__(self, d0, L, step=2e-3, kp=None, kd=None, mode=None, tau=None, tau_p=None, h_floor=None,
                 hdot=None, a_min=A_MIN, a_max=A_MAX, hdot_open=None):
        self.d0, self.L, self.step = float(d0), float(L), float(step)
        self.kp = float(kp) if kp is not None else _env_float("PLATOONX_SS_KP", KP)
        self.kd = float(kd) if kd is not None else _env_float("PLATOONX_SS_KD", KD)
        self.mode = (mode or os.environ.get("PLATOONX_SS_MODE", "a")).strip().lower()
        if self.mode not in ("a", "u"):
            self.mode = "a"
        self.tau = float(tau) if tau is not None else _env_float("PLATOONX_SS_TAU", TAU_DEFAULT)
        self.tau_p = tau_p
        if h_floor is None:
            h_floor = h_floor_for(self.mode, self.tau, tau_p, self.kp, self.kd)
        self.h_floor = max(0.05, float(h_floor))
        self.hdot = float(hdot) if hdot is not None else _env_float("PLATOONX_SS_HDOT", HDOT_SLOW)
        _ho = hdot_open if hdot_open is not None else os.environ.get("PLATOONX_SS_HDOT_OPEN")
        try:                                  # R3: opening rate (None = same as closing: the validated default)
            self.hdot_open = float(_ho) if _ho not in (None, "") else None
        except (TypeError, ValueError):
            self.hdot_open = None
        self.a_min, self.a_max = a_min, a_max
        self.u = 0.0
        self.h = None                       # time gap actually used
        self.last_h = self.h_floor
        self._req = None
        self._fast = False
        self._stale = False
        self.t_prev = None
        self._pp = None                     # (sim_time, velocity) of the previous distinct predecessor packet
        self.a_p_est = None                 # predecessor's ACHIEVED acceleration, from its broadcast speeds
        self.a_p_exp = None                 # predecessor's EXPECTED acceleration: its command through tau_p
        self._mis_t = self._ok_t = 0.0
        self.distrust = False               # predecessor not doing what it commands (mode "u")

    def note(self):
        src = "commanded" if self.mode == "u" else "measured"
        return (f"[sscacc] string-stable CACC: feed-forward = predecessor's {src} acceleration, kp {self.kp:g}, "
                f"kd {self.kd:g}, time-gap floor {self.h_floor:.3f} s (tau {self.tau:g} s) -> ||Gamma||inf <= 1 "
                f"proven for constant h (PLATOON-X_String_Stability.md); h changes followed at <= {self.hdot:g} s/s"
                + (f" (opening at <= {self.hdot_open:g} s/s)" if self.hdot_open is not None else ""))

    def _track_h(self, req, dt, restart):
        req = max(self.h_floor, req)
        if restart or self.h is None:
            self.h, self._req, self._fast = req, req, False
            return self.h
        if abs(req - self._req) > STEP_JUMP:
            self._fast = True                                  # a manoeuvre step (gap opening/closing)
        self._req = req
        rate = HDOT_STEP if self._fast else self.hdot
        d = req - self.h
        if self.hdot_open is not None and d > 0.0 and not self._fast:
            rate = max(rate, self.hdot_open)          # R3: open fast, close slowly
        if rate <= 0.0:
            self.h = req
        else:
            self.h += max(-rate * dt, min(rate * dt, d))
        if abs(req - self.h) < 1e-4:
            self._fast = False
        return self.h

    def _check_predecessor(self, pmsg, u_p, dt):
        """Mode "u": compare what the predecessor commands (through its lag) with what it achieves."""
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
        if self.a_p_exp - self.a_p_est > FF_MISMATCH:
            self._mis_t += dt
            self._ok_t = 0.0
        else:
            self._ok_t += dt
        if self._mis_t > FF_MISMATCH_T:
            self.distrust = True
        if self._ok_t > FF_CLEAR_T:
            self._mis_t, self.distrust = 0.0, False
        return min(u_p, self.a_p_est) if self.distrust else u_p

    def compute(self, ego, pmsg, lmsg, t, h):
        """ego: .x .vx .acceleration ; pmsg: the predecessor's held V2V message (lmsg is not used)."""
        if pmsg is None:
            self.t_prev = None                                 # restart cleanly when data arrives
            return 0.0                                         # same as the frozen CACC without data
        a_meas = _sane(ego.acceleration)
        a_ff = _sane(pmsg.acceleration)
        restart = self.t_prev is None or (t - self.t_prev) > REENTRY_S or t < self.t_prev
        age = t - getattr(pmsg, "sim_time", t)
        if age > STALE_ON:
            self._stale = True                                 # V2V dark: the law brakes on old data, like the
        elif self._stale and age < STALE_OFF:                  # frozen CACC; when fresh packets return, restart
            self._stale, restart = False, True                 # bumplessly (e.g. after the ACC fallback)
        if restart:
            dt = self.step
        elif t > self.t_prev:
            dt = min(0.1, t - self.t_prev)
        elif t == 0.0:
            dt = self.step                                     # caller passes no time: one call per step
        else:
            dt = 0.0                                           # a second call within the same step
        self.t_prev = t
        if restart:
            self.u = max(self.a_min, min(self.a_max, a_meas))  # bumpless (re)start from what the car does
        req = float(h) if h else self.h_floor
        hh = self._track_h(req, dt, restart)
        self.last_h = hh
        if self.mode == "u":
            a_ff = self._check_predecessor(pmsg, a_ff, dt)
        v = float(ego.vx)
        e = (pmsg.x - ego.x - self.L) - (self.d0 + hh * v)
        de = pmsg.velocity - v - hh * a_meas
        self.u += dt / hh * (-self.u + self.kp * e + self.kd * de + a_ff)
        self.u = max(self.a_min, min(self.a_max, self.u))      # state clamp = anti-windup
        return self.u
