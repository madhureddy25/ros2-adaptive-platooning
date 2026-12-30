# -*- coding: utf-8 -*-
"""
fallback2.py  --  upgraded CACC <-> ACC switching ('+acc2' modes; PLATOON-X_Controller_Upgrades.md). ADDITIVE:
the original switching of the '+acc' modes (chrono_six_adaptive.py, phase2/control.py) is unchanged.

What changes against '+acc' (dark > 0.5 s -> ACC; back after the age stayed < 0.25 s for 0.5 s; ACC gap max(0.9, h)):
  U1  hand back once the age stayed < 0.40 s (not 0.25 s) for 0.5 s -> a slow but steady link (10 Hz, 0.2 s) no
      longer keeps the platoon in ACC for ever; ACC gap max(1.0 s, the gap the follower keeps) (1.0 s is string stable
      for lags up to 0.49 s, design lag 0.41 s; 0.9 s was just below the floor)
  U2  cross-check: the V2V picture (predecessor message extrapolated to now) is compared with the range sensor;
      if the clear gap differs by more than 1.5 m + 5 % or the relative speed by more than 1.5 m/s for 0.2 s, the
      follower switches to ACC at once (wrong but fresh data: GPS jump, spoofed or corrupted messages), and hands
      back only after 1 s of agreement
  U3  confirm before switching: a short outage (age 0.5-1.0 s) keeps CACC while V2V and sensor agree and the gap is
      not closing; ACC at once when they disagree, when the gap closes faster than 0.5 m/s after 0.5 s of silence, or
      after 1 s of silence (bursty loss no longer flips the platoon to ACC half of the time)
  U6  always-on collision guard on the range sensor (the Phase-2 guard: never accelerate towards a close car, brake
      at least hard enough to stop the closing before contact); inactive in normal following
The same rules run vectorised in ccp_twin.simulate(fb_release="fresh", xcheck=True, guard=True, acc_h0=1.0,
fb_trigger="confirm"), where they were screened (upgrade_lab.py); test_fallback2.py checks this module.

FallbackV3 ('+acc3' modes, 2026-11-29; refinements after the Chrono validation of '+acc2', both OFF in FallbackV2):
  R1  fresh agreement clock: only a disagreement seen on FRESH data (age < FB_OFF) restarts the 1-s agreement clock
      that the hand-back waits for. During a blackout the extrapolated old message drifts away from the range sensor;
      under '+acc2' that kept the follower in ACC about 1 s longer after every blackout. Stale disagreement still
      counts towards switching to ACC (U3), and wrong-but-fresh data (GPS jump) still blocks the hand-back.
  R2  sensor-corrected CACC: when, on fresh data, only the POSITION disagrees (relative speeds agree) and the V2V
      picture claims MORE gap than the range sensor sees (the dangerous direction), the follower does not drop to plain
      ACC: it keeps CACC with the V2V speed / acceleration feed-forward and removes the position bias, i.e. it spaces
      on the smaller of the two gaps. The bias (V2V gap - sensor gap, >= 0) is set after XC_T s of disagreement,
      follows slow drift (BIAS_TAU) and is dropped after XC_CLEAR s of agreement. A disagreement in the safe direction
      (V2V claims less gap) keeps CACC on the V2V gap. Relative-speed disagreement still means ACC. The caller applies
      the correction to the predecessor message before the CACC law runs (fb.corr / fb.bias, see shift_x()).
  ccp_twin.simulate(..., xc_fresh=True, pos_corr=True) runs the same rules vectorised; test_fallback3.py checks them.

Use (per follower, every simulation step):
    fb = FallbackV2(d0=STANDSTILL_DIST)
    a_des, mode = fb.step(t, dt, age, a_cacc, v_ego, trk, h_gap, pred_msg)
        age      information age of the predecessor's held message (s; 0 before the first message)
        a_cacc   what the CACC law asks for
        trk      acc_fallback.RangeTracker state (clear gap, gap rate, time since the last valid return)
        h_gap    the time gap the follower is keeping (adaptive law, ccp policy or sscacc floor)
        pred_msg (clear gap, relative speed) predicted from the predecessor's message, or None
    mode in {"CACC", "ACC", "BLEND"}, with "+corr" (FallbackV3, CACC on the corrected gap) and "+guard" appended
    FallbackV3: before the CACC law runs, use  pmsg = shift_x(pmsg, -fb.bias) if fb.corr else pmsg
"""
from __future__ import annotations

import acc_fallback as AF

FB_ON = 0.50          # s  silence after which a closing gap triggers ACC at once
FB_HARD = 1.00        # s  silence after which ACC is taken regardless
FB_CLOSE = 0.50       # m/s closing speed on the range sensor that counts as "closing"
FB_OFF = 0.40         # s  the age must stay below this ...
FB_HOLD = 0.50        # s  ... for this long before handing back (U1)
FB_BLEND = 0.50       # s  bumpless hand-back (never less braking than CACC asks)
ACC_H0 = 1.00         # s  ACC time-gap floor (U1)
XC_GAP, XC_REL, XC_VEL = 1.5, 0.05, 1.5     # m, -, m/s  cross-check tolerances (U2)
XC_T, XC_CLEAR = 0.20, 1.00                 # s  disagreement needed to switch / agreement needed to hand back
G_MARGIN, G_GAP, G_MIN_NEED = 1.0, 3.0, 0.5  # collision guard (= phase2/control.py _guard)
SENSOR_LOST = AF.LOST_GRACE                  # s  a range track older than this is not used
BIAS_TAU = 1.0                               # s  R2: time constant with which the position bias follows slow drift


def predict(msg, t):
    """Predecessor state extrapolated to now from its message (same as the CHRONO-6B compensation)."""
    if msg is None:
        return None
    age = max(0.0, t - msg.sim_time)
    return (msg.x + msg.velocity * age + 0.5 * msg.acceleration * age * age,
            msg.velocity + msg.acceleration * age)


def shift_x(msg, dx):
    """Copy of a V2V message with its position moved by dx (R2: remove the bias seen by the range sensor)."""
    if msg is None:
        return None
    import copy
    m = copy.copy(msg)
    try:
        m.x = msg.x + dx
    except Exception:                       # immutable message type: rebuild it with the same fields
        m = type(msg)(**{**{k: getattr(msg, k) for k in ("sender_id", "sequence_number", "sim_time", "x",
                                                            "velocity", "acceleration")}, "x": msg.x + dx})
    return m


def guard_limit(trk):
    """Lowest acceleration the collision guard allows (None = no limit); trk = (gap, gap rate, since)."""
    d, vrel, since = trk
    if d is None or since > SENSOR_LOST:
        return None
    lim = None
    closing = -vrel
    room = max(0.2, d - G_MARGIN)
    need = closing * closing / (2.0 * room)
    if closing > 0.05 and need > G_MIN_NEED:
        lim = -need - 0.3
    if d < G_GAP:
        lim = 0.0 if lim is None else min(lim, 0.0)
        if closing > 0.01:
            lim = min(lim, -0.5 - need)
        if d < G_MARGIN and closing > 0.0:
            lim = -4.0
    return lim


class FallbackV2:
    def __init__(self, d0, guard=True, a_min=-4.0, fresh_clock=False, pos_correct=False):
        self.sacc = AF.SensorACC(d0)
        self.guard = guard
        self.a_min = a_min
        self.fresh_clock = bool(fresh_clock)     # R1 (FallbackV3)
        self.pos_correct = bool(pos_correct)     # R2 (FallbackV3)
        self.corr = False                        # R2 state: CACC on the sensor-corrected gap
        self.bias = 0.0                          #    V2V gap - sensor gap (m, >= 0) removed from the predecessor x
        self.pos_t = 0.0
        self.clr_t = 0.0
        self.corr_events = 0
        self.on = False
        self.ok_since = None
        self.blend_from = None
        self.bad_t = 0.0
        self.good_t = 99.0
        self.switches = 0            # CACC -> ACC transitions
        self.xc_triggers = 0         # ... of which caused by the cross-check alone
        self.guard_steps = 0
        self.last = {}

    def _corr_update(self, dt, fv, diff, tol):
        """R2 state machine. fv: fresh data and the relative speeds agree; diff = V2V gap - sensor gap."""
        if not fv:
            self.pos_t = 0.0
            return
        resid = diff - (self.bias if self.corr else 0.0)
        self.pos_t = self.pos_t + dt if resid > tol else 0.0
        if self.pos_t > XC_T:                     # V2V claims more gap than the sensor sees: (re)set the bias
            if not self.corr:
                self.corr_events += 1
            self.corr, self.bias, self.pos_t, self.clr_t = True, max(0.0, diff), 0.0, 0.0
            return
        if self.corr:
            self.bias += min(1.0, dt / BIAS_TAU) * (max(0.0, diff) - self.bias)
            self.clr_t = self.clr_t + dt if diff < tol else 0.0
            if self.clr_t >= XC_CLEAR:            # the V2V position is right again
                self.corr, self.bias, self.clr_t = False, 0.0, 0.0

    def step(self, t, dt, age, a_cacc, v_ego, trk, h_gap, pred_msg=None):
        d, rate, since = trk
        valid = d is not None and since <= SENSOR_LOST
        fresh = age < FB_OFF
        # ---- U2: does the V2V picture agree with the range sensor?
        bad = False
        if valid and pred_msg is not None:
            gap_v2v, vrel_v2v = pred_msg
            tol = XC_GAP + XC_REL * abs(d)
            vel_bad = abs(vrel_v2v - rate) > XC_VEL
            if self.pos_correct:                  # R2: a fresh position-only disagreement is corrected, not ACC
                self._corr_update(dt, fresh and not vel_bad, gap_v2v - d, tol)
                resid = gap_v2v - d - (self.bias if self.corr else 0.0)
                bad = vel_bad or (abs(resid) > tol and not fresh)
            else:
                bad = (abs(gap_v2v - d) > tol) or vel_bad
        elif self.pos_correct:
            self.pos_t = 0.0
        if bad:
            self.bad_t += dt
            if not self.fresh_clock or fresh:     # R1: stale disagreement does not restart the agreement clock
                self.good_t = 0.0
        else:
            self.bad_t = 0.0
            self.good_t += dt                     # no contradicting evidence (also when the sensor has no target)
        # ---- switching
        if not self.on:
            closing = (rate < -FB_CLOSE) if valid else True
            trig_age = age > FB_HARD or (age > FB_ON and closing)          # U3
            trig_xc = self.bad_t > XC_T                                    # U2
            if trig_age or trig_xc:
                self.on, self.ok_since, self.blend_from = True, None, None
                self.switches += 1
                if trig_xc and not trig_age:
                    self.xc_triggers += 1
        else:
            if age < FB_OFF and self.good_t >= XC_CLEAR:                   # U1 (+ agreement, U2)
                if self.ok_since is None:
                    self.ok_since = t
                elif t - self.ok_since >= FB_HOLD:
                    self.on, self.blend_from = False, t
            else:
                self.ok_since = None
        a_acc = self.sacc.command(v_ego, trk, max(ACC_H0, h_gap))
        if self.on:
            a, mode = a_acc, "ACC"
        elif self.blend_from is not None and t - self.blend_from < FB_BLEND:
            w = (t - self.blend_from) / FB_BLEND
            a, mode = min(w * a_cacc + (1.0 - w) * a_acc, a_cacc), "BLEND"
        else:
            a, mode = a_cacc, "CACC"
        if self.corr and not self.on:
            mode += "+corr"
        # ---- U6: collision guard
        if self.guard:
            lim = guard_limit(trk)
            if lim is not None and lim < a:
                a = max(self.a_min, lim)
                mode += "+guard"
                self.guard_steps += 1
        self.last = dict(bad=bad, bad_t=self.bad_t, good_t=self.good_t, a_acc=a_acc, corr=self.corr, bias=self.bias)
        return a, mode


class FallbackV3(FallbackV2):
    """'+acc3': FallbackV2 + R1 (fresh agreement clock) + R2 (sensor-corrected CACC on position-only faults)."""

    def __init__(self, d0, guard=True, a_min=-4.0):
        super().__init__(d0, guard=guard, a_min=a_min, fresh_clock=True, pos_correct=True)
