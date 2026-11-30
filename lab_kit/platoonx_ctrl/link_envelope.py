"""
link_envelope.py - Link reliability estimator + link-aware speed/acceleration envelope.

Port of the simulation module (original_sim_code/link_envelope.py). The logic is unchanged:

    info-age -> LinkReliabilityEstimator -> band NORMAL / WARNING / CRITICAL
    controller a_des -> LinkAwareEnvelope -> a_safe -> safety supervisor
        1. feed-forward trust  leader a>0 scaled by exp(-(age-S0_FF)/TAU_FF), braking passed in full
        2. speed governor      a <= K_V * (v_cap + headroom - v)
        3. acceleration clip   a <= A_MAX[band]  (only above RECOVER_FRAC of the cap; braking untouched)

Rover changes (no change to the logic):
  * every time constant uses the real loop dt instead of the fixed 2 ms simulation step;
  * the vehicle-scale limits (A_MAX, VCAP_RATE, headroom) live in EnvelopeConfig so rover values
    can be used. The defaults of EnvelopeConfig are the simulation (HMMWV) values.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Dict

NORMAL, WARNING, CRITICAL = "NORMAL", "WARNING", "CRITICAL"
_RANK = {NORMAL: 0, WARNING: 1, CRITICAL: 2}


@dataclass
class EstimatorConfig:
    t_warn_up: float = 0.120     # s mean age above -> WARNING
    t_crit_up: float = 0.250     # s mean age above -> CRITICAL
    t_warn_down: float = 0.100   # s below -> back to NORMAL (hysteresis)
    t_crit_down: float = 0.220   # s below -> leave CRITICAL (hysteresis)
    t_blackout: float = 0.500    # s instantaneous age above -> CRITICAL at once
    hold_up: float = 1.0         # s dwell before a band may improve
    ema_tau: float = 1.0         # s mean-age filter
    peak_win_s: float = 1.0      # s window for the feed-forward peak age


@dataclass
class EnvelopeConfig:
    v_cap_frac: Dict[str, float] = field(default_factory=lambda: {NORMAL: 1.00, WARNING: 1.00, CRITICAL: 0.75})
    a_max: Dict[str, float] = field(default_factory=lambda: {NORMAL: 3.00, WARNING: 1.00, CRITICAL: 0.50})
    k_v: float = 0.5                 # 1/s speed-governor gain
    vcap_rate: float = 0.6           # m/s^2 how fast the cap itself may move
    follower_headroom: float = 1.0   # m/s followers may exceed the platoon cap to close gaps
    recover_frac: float = 0.80       # below this fraction of the cap the band ceiling is lifted
    s0_ff: float = 0.10              # s age below which feed-forward is fully trusted
    tau_ff: float = 0.30             # s feed-forward trust decay


class LinkReliabilityEstimator:
    """Grades one vehicle's link from the age of its newest usable message."""

    def __init__(self, cfg: EstimatorConfig | None = None) -> None:
        self.cfg = cfg or EstimatorConfig()
        self.mean = 0.0
        self.band = NORMAL
        self._better_since = None
        self._peak: deque = deque()   # (t, age)

    def update(self, age: float, now: float, dt: float) -> str:
        c = self.cfg
        if not math.isfinite(age):
            age = 10.0
        a = min(1.0, max(0.0, dt / c.ema_tau))
        self.mean = (1 - a) * self.mean + a * age
        self._peak.append((now, age))
        while self._peak and now - self._peak[0][0] > c.peak_win_s:
            self._peak.popleft()

        if age > c.t_blackout:
            want = CRITICAL
        elif self.band == CRITICAL:
            want = CRITICAL if self.mean > c.t_crit_down else (WARNING if self.mean > c.t_warn_down else NORMAL)
        elif self.band == WARNING:
            want = CRITICAL if self.mean > c.t_crit_up else (WARNING if self.mean > c.t_warn_down else NORMAL)
        else:
            want = CRITICAL if self.mean > c.t_crit_up else (WARNING if self.mean > c.t_warn_up else NORMAL)

        if _RANK[want] > _RANK[self.band]:            # worsening: immediate
            self.band = want
            self._better_since = None
        elif _RANK[want] < _RANK[self.band]:          # improving: only after hold_up
            if self._better_since is None:
                self._better_since = now
            elif now - self._better_since >= c.hold_up:
                self.band = want
                self._better_since = None
        else:
            self._better_since = None
        return self.band

    def ff_age(self) -> float:
        """Peak age over the last second (steady between packets, rises at once in a blackout)."""
        return max(x[1] for x in self._peak) if self._peak else self.mean


def worst(bands) -> str:
    return max(bands, key=lambda b: _RANK[b]) if bands else NORMAL


class SpeedCap:
    """Rate-limited speed cap (the leader uses it as its ceiling; followers as their reference)."""

    def __init__(self, v_nom: float, cfg: EnvelopeConfig | None = None) -> None:
        self.cfg = cfg or EnvelopeConfig()
        self.v_nom = v_nom
        self.v_cap = v_nom

    def update(self, band: str, dt: float, freeze: bool = False) -> float:
        """freeze=True holds the cap (LEADER while its own link is blacked out: followers would not
        see a leader slowdown they receive no messages about, so the leader must not create one)."""
        if freeze:
            return self.v_cap
        target = self.cfg.v_cap_frac[band] * self.v_nom
        step = self.cfg.vcap_rate * dt
        self.v_cap += max(-step, min(step, target - self.v_cap))
        return self.v_cap


def ff_trust(age: float, a_leader: float = 0.0, cfg: EnvelopeConfig | None = None) -> float:
    c = cfg or EnvelopeConfig()
    if a_leader < 0.0 or age <= c.s0_ff:
        return 1.0
    return math.exp(-(age - c.s0_ff) / c.tau_ff)


def ff_accel(a_leader: float, age: float, cfg: EnvelopeConfig | None = None) -> float:
    """Leader acceleration for the feed-forward: positive part fades with age, braking kept in full."""
    return a_leader if a_leader <= 0.0 else a_leader * ff_trust(age, a_leader, cfg)


class LinkAwareEnvelope:
    """Per-follower envelope applied to any controller's desired acceleration."""

    def __init__(self, cfg: EnvelopeConfig | None = None) -> None:
        self.cfg = cfg or EnvelopeConfig()
        self.last = dict(band=NORMAL, v_cap=None, a_in=0.0, a_out=0.0, limited_by="none")

    def apply(self, a_des: float, v: float, band: str, v_cap: float) -> float:
        c = self.cfg
        a, why = a_des, "none"
        a_gov = c.k_v * ((v_cap + c.follower_headroom) - v)          # (2) speed governor
        if a > a_gov:
            a, why = a_gov, "speed"
        ceil = c.a_max[band] if v >= c.recover_frac * v_cap else c.a_max[NORMAL]   # (3) accel ceiling
        if a > ceil:
            a, why = ceil, "accel"
        a = min(a, a_des) if a_des < 0 else a                        # never limit braking
        self.last = dict(band=band, v_cap=v_cap, a_in=a_des, a_out=a, limited_by=why)
        return a
