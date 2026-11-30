#!/usr/bin/env python3
"""
PLATOON-X  -  Link-aware speed & acceleration envelope  (ADDITIVE; frozen src/ untouched)

Objective 3 says the controller adapts spacing, SPEED and ACCELERATION to link quality.
Spacing was already adapted (adaptive time-gap, KGAIN=7). This module adds the other two,
driven by the same signal (information age), and works with ANY controller because it only
post-processes the desired acceleration a_des that the controller produced.

    info-age -> LinkReliabilityEstimator -> band NORMAL / WARNING / CRITICAL
                                              |
    controller a_des ------------------> LinkAwareEnvelope ------> a_safe -> safety supervisor
                                           1. feed-forward trust  leader a>0 scaled by exp(-(age-S0)/TAU_FF),
                                                                  leader a<0 (braking) passed in full
                                           2. speed governor      a <= K_V * (v_cap - v)
                                           3. acceleration clip   a <= A_MAX[band]   (braking untouched)

Design rules
  * Acceleration ceiling only above RECOVER_FRAC of the cap (stops surges at speed, allows
    recovery after a hard brake so the squeeze is not pushed down the string).
  * Never reduces braking authority: only the positive side of a_des is limited.
  * Worsening is applied at once; improving waits HOLD_UP seconds (hysteresis + dwell)
    so the band does not chatter.
  * Deterministic and stateless across vehicles except per-vehicle filters; no LLM involved.
  * In a blackout the LEADER holds its speed (cap frozen) and only the followers back off;
    a leader slowdown during a blackout is invisible to the followers and would close gaps.
  * Bands use the project's existing info-age thresholds (<=120 ms GOOD, <=250 ms DEGRADED,
    else POOR), renamed NORMAL / WARNING / CRITICAL.
"""
import math
from collections import deque

NORMAL, WARNING, CRITICAL = "NORMAL", "WARNING", "CRITICAL"
_RANK = {NORMAL: 0, WARNING: 1, CRITICAL: 2}

# ---------------- estimator parameters ----------------
T_WARN_UP   = 0.120   # s  mean age above this -> WARNING   (project GOOD/DEGRADED edge)
T_CRIT_UP   = 0.250   # s  mean age above this -> CRITICAL  (project DEGRADED/POOR edge)
T_WARN_DOWN = 0.100   # s  must fall below this to return to NORMAL   (hysteresis)
T_CRIT_DOWN = 0.220   # s  must fall below this to leave CRITICAL     (hysteresis)
T_BLACKOUT  = 0.500   # s  instantaneous age above this -> CRITICAL at once (blackout)
HOLD_UP     = 1.0     # s  dwell before a band may improve
EMA_TAU     = 1.0     # s  mean-age filter (same as the adaptive time-gap layer)

# ---------------- envelope parameters (starting values; tune by sweep) ----------------
# v3: WARNING keeps full speed. On the Chrono twin a WARNING cap (a) made the leader hold a reachable
# speed and flip throttle on/off (rough ride for everyone behind it) and (b) delayed the leader's visible
# braking so that it could fall inside a blackout. WARNING conditions were already safe (TTC p5 ~11.5 s);
# the adaptive time-gap handles them. Speed is reduced only when the link is CRITICAL.
V_CAP_FRAC = {NORMAL: 1.00, WARNING: 1.00, CRITICAL: 0.75}   # speed cap as fraction of cruise
A_MAX      = {NORMAL: 3.00, WARNING: 1.00, CRITICAL: 0.50}   # m/s^2 max acceleration
K_V        = 0.5      # 1/s  speed-governor gain
VCAP_RATE  = 0.6      # m/s^2  how fast the cap itself may move (no sudden braking)
FOLLOWER_HEADROOM = 1.0   # m/s followers may exceed the platoon cap to close gaps
RECOVER_FRAC = 0.80    # below this fraction of the cap the band ceiling is lifted (recovery)
# NOTE (v2): a one-sided jerk limiter (slow rises, instant drops) was REMOVED. On the Chrono twin's
# noisy command it ratcheted the mean command down (~-0.2 m/s^2), the follower kept falling behind,
# and the closed loop became rougher (controller-command jerk 6.8 vs 1.2 without the envelope).
S0_FF      = 0.10     # s  age below which feed-forward is fully trusted
TAU_FF     = 0.30     # s  feed-forward trust decay


class LinkReliabilityEstimator:
    """Grades one follower's link from the age of its newest usable message."""

    def __init__(self, step):
        self.step = step
        self.mean = 0.0
        self.band = NORMAL
        self._better_since = None
        self.peak = deque(maxlen=max(1, int(1.0 / step)))

    def update(self, age, t):
        a = self.step / EMA_TAU
        self.mean = (1 - a) * self.mean + a * age
        self.peak.append(age)

        # band the measurement suggests, with hysteresis thresholds depending on current band
        if age > T_BLACKOUT:
            want = CRITICAL
        elif self.band == CRITICAL:
            want = CRITICAL if self.mean > T_CRIT_DOWN else (WARNING if self.mean > T_WARN_DOWN else NORMAL)
        elif self.band == WARNING:
            want = CRITICAL if self.mean > T_CRIT_UP else (WARNING if self.mean > T_WARN_DOWN else NORMAL)
        else:
            want = CRITICAL if self.mean > T_CRIT_UP else (WARNING if self.mean > T_WARN_UP else NORMAL)

        if _RANK[want] > _RANK[self.band]:          # worsening: immediate
            self.band = want; self._better_since = None
        elif _RANK[want] < _RANK[self.band]:        # improving: only after HOLD_UP
            if self._better_since is None:
                self._better_since = t
            elif t - self._better_since >= HOLD_UP:
                self.band = want; self._better_since = None
        else:
            self._better_since = None
        return self.band


def ff_age(est):
    """Age to use for feed-forward trust: the PEAK age over the last second. In steady running this
    is the top of the per-packet sawtooth (constant, so no wobble at the packet rate); in a blackout
    it rises at once (so stale 'speed up' information fades immediately). The EMA mean was tried and
    rejected: it rises too slowly at blackout onset (point-mass worst case went to -0.23 m)."""
    return max(est.peak) if est.peak else est.mean


def worst(bands):
    return max(bands, key=lambda b: _RANK[b]) if bands else NORMAL


class SpeedCap:
    """Rate-limited speed cap shared by the platoon (leader uses it as its ceiling)."""

    def __init__(self, v_nom, step):
        self.v_nom = v_nom; self.step = step; self.v_cap = v_nom

    def update(self, band, freeze=False):
        """freeze=True holds the cap (used by the LEADER while its link is blacked out:
        followers cannot see a leader slowdown they receive no messages about, so the
        leader must not create one; the followers back off instead)."""
        if freeze:
            return self.v_cap
        target = V_CAP_FRAC[band] * self.v_nom
        dv = max(-VCAP_RATE * self.step, min(VCAP_RATE * self.step, target - self.v_cap))
        self.v_cap += dv
        return self.v_cap


def ff_accel(a_leader, age):
    """Leader acceleration as the follower's feed-forward should use it. Continuous in a_leader
    (no switching at zero): the positive part fades with age, the braking part is kept in full.
    Pass ff_age(estimator), not the raw per-packet age: the raw age is a sawtooth and makes the
    feed-forward weight wobble at the packet rate (seen on the Chrono twin)."""
    return a_leader if a_leader <= 0.0 else a_leader * ff_trust(age, a_leader)


def ff_trust(age, a_leader=0.0):
    """Feed-forward weight in [0,1]. Stale 'speed up' information is trusted less as it ages;
    a stale BRAKING signal is always kept at full weight (it is the best evidence of a slowdown
    the follower cannot otherwise see, e.g. during a blackout)."""
    if a_leader < 0.0 or age <= S0_FF:
        return 1.0
    return math.exp(-(age - S0_FF) / TAU_FF)


class LinkAwareEnvelope:
    """Per-follower envelope applied to any controller's desired acceleration."""

    def __init__(self, step):
        self.step = step; self.a_prev = 0.0
        self.last = dict(band=NORMAL, v_cap=None, a_in=0.0, a_out=0.0, limited_by="none")

    def apply(self, a_des, v, band, v_cap):
        a = a_des; why = "none"
        # (2) speed governor - follower may run a little above the platoon cap to close gaps
        a_gov = K_V * ((v_cap + FOLLOWER_HEADROOM) - v)
        if a > a_gov:
            a = a_gov; why = "speed"
        # (3) acceleration ceiling for this band (braking side untouched). It stops SURGES AT
        #     SPEED on stale data. A vehicle recovering from well below its cap (e.g. after a hard
        #     brake) must be allowed to speed up, or its own follower gets squeezed behind it.
        ceil = A_MAX[band] if v >= RECOVER_FRAC * v_cap else A_MAX[NORMAL]
        if a > ceil:
            a = ceil; why = "accel"
        # never limit braking: if the controller asked to brake harder, give it that
        a = min(a, a_des) if a_des < 0 else a
        self.a_prev = a
        self.last = dict(band=band, v_cap=v_cap, a_in=a_des, a_out=a, limited_by=why)
        return a


# ---------------- self-test (pure python, no Chrono) ----------------
if __name__ == "__main__":
    step = 2e-3; ok = True
    est = LinkReliabilityEstimator(step)
    seq = []
    t = 0.0
    for age, dur in ((0.08, 3), (0.18, 3), (0.32, 3), (0.70, 0.5), (0.08, 6)):
        for _ in range(int(dur / step)):
            seq.append((t, est.update(age, t))); t += step
    bands = [b for _, b in seq]
    def band_at(tt): return min(seq, key=lambda s: abs(s[0] - tt))[1]
    ok &= band_at(2.9) == NORMAL
    ok &= band_at(5.9) == WARNING
    ok &= band_at(8.9) == CRITICAL
    ok &= band_at(9.2) == CRITICAL                 # blackout spike
    ok &= band_at(9.8) == CRITICAL                 # dwell: no instant recovery
    ok &= band_at(15.4) == NORMAL                  # recovered after dwell + filter
    flips = sum(1 for i in range(1, len(bands)) if bands[i] != bands[i - 1])
    ok &= flips <= 6                               # no chattering
    env = LinkAwareEnvelope(step)
    ok &= env.apply(-5.0, 20.0, CRITICAL, 15.0) == -5.0          # braking untouched
    env = LinkAwareEnvelope(step); env.a_prev = 3.0
    ok &= abs(env.apply(3.0, 13.0, CRITICAL, 15.0) - 0.5) < 1e-9 # accel clipped at speed in CRITICAL
    env = LinkAwareEnvelope(step); env.a_prev = 3.0
    ok &= abs(env.apply(3.0, 8.0, CRITICAL, 15.0) - 3.0) < 1e-9  # recovery from low speed allowed
    env = LinkAwareEnvelope(step); env.a_prev = 3.0
    ok &= env.apply(3.0, 20.0, WARNING, 18.0) < 0.0              # above cap -> governor slows
    ok &= ff_trust(0.05) == 1.0 and ff_trust(0.4, 1.0) < 0.4 and ff_trust(0.9, -2.0) == 1.0
    ok &= ff_accel(-2.0, 0.9) == -2.0 and abs(ff_accel(1e-9, 0.9)) < 1e-8 and ff_accel(1.0, 0.4) < 0.4
    print("band changes:", flips)
    print("SELF-TEST:", "PASS" if ok else "FAIL")
