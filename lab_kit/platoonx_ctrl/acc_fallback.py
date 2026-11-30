"""
acc_fallback.py - CACC -> ACC fallback on the onboard range sensor (LiDAR), alpha-beta range tracker.

Port of original_sim_code/acc_fallback.py + the switching logic of chrono_six_adaptive.py.

    RangeTracker.update(distance, valid, now)  -> (gap, closing_rate, time_since_last_valid)
    SensorACC.command(v_ego, track, h)         -> a_des   (k_p 0.45, k_d 0.9 as in simulation)
    FallbackSwitch.update(pred_age, now)       -> mode  CACC / ACC / BLEND

Switching rule (validated in the blackout + hard-brake stress tests):
    enter ACC   immediately when the predecessor message age > FB_ON  (0.50 s)
    back to CACC only after the age stayed < FB_OFF (0.25 s) for FB_HOLD (0.50 s)
    hand-back blended over FB_BLEND (0.50 s), never braking less than CACC asks:
        a = min(w * a_cacc + (1 - w) * a_acc, a_cacc),  w: 0 -> 1
    ACC headway = max(ACC_H0, current CACC time gap)  (switching never tightens the gap)

Rover change: the simulation detected a new LiDAR reading by object identity; here the caller
passes the reading itself (distance, valid) and its timestamp, which matches LidarModule output.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

Track = Tuple[Optional[float], float, float]


class RangeTracker:
    """Alpha-beta tracker on the clear gap. Call EVERY control cycle; pass new=True only when the
    LiDAR produced a new reading (otherwise it predicts through the gap between readings)."""

    def __init__(self, alpha: float = 0.6, beta: float = 0.2) -> None:
        self.alpha, self.beta = alpha, beta
        self.d: Optional[float] = None
        self.v = 0.0
        self._t_prev: Optional[float] = None
        self._t_meas: Optional[float] = None
        self._t_valid: Optional[float] = None

    def update(self, distance: Optional[float], valid: bool, now: float, new: bool = True) -> Track:
        if self.d is not None and self._t_prev is not None:
            self.d += self.v * max(0.0, now - self._t_prev)            # predict every cycle
        self._t_prev = now
        if new and valid and distance is not None and math.isfinite(distance):
            if self.d is None:
                self.d, self.v = distance, 0.0
            else:
                T = max(1e-3, now - self._t_meas) if self._t_meas is not None else 1e-3
                r = distance - self.d
                self.d += self.alpha * r
                self.v += (self.beta / T) * r
            self._t_meas = now
            self._t_valid = now
        since = (now - self._t_valid) if self._t_valid is not None else math.inf
        return self.d, self.v, since


class SensorACC:
    """ACC law on tracked inputs (no V2V: no feed-forward, closing speed from the tracker)."""

    def __init__(self, d0: float, k_p: float = 0.45, k_d: float = 0.9, a_min: float = -4.0,
                 a_max: float = 2.5, lost_grace: float = 0.6, lost_decel: float = -1.0) -> None:
        self.d0, self.k_p, self.k_d = d0, k_p, k_d
        self.a_min, self.a_max = a_min, a_max
        self.lost_grace, self.lost_decel = lost_grace, lost_decel

    def command(self, ego_v: float, track: Track, h: float) -> float:
        d, v_rel, since = track
        if d is None or since > self.lost_grace:
            return self.lost_decel                     # no target for a while: ease off
        a = self.k_p * (d - (self.d0 + h * ego_v)) + self.k_d * v_rel
        return max(self.a_min, min(self.a_max, a))


class FallbackSwitch:
    CACC, ACC, BLEND = "CACC", "ACC", "BLEND"

    def __init__(self, fb_on: float = 0.50, fb_off: float = 0.25, fb_hold: float = 0.50,
                 fb_blend: float = 0.50) -> None:
        self.fb_on, self.fb_off, self.fb_hold, self.fb_blend = fb_on, fb_off, fb_hold, fb_blend
        self.on = False
        self._ok_since: Optional[float] = None
        self._blend_from: Optional[float] = None
        self.switches = 0

    def update(self, pred_age: float, now: float) -> str:
        if not self.on:
            if pred_age > self.fb_on:
                self.on = True
                self._ok_since = None
                self._blend_from = None
                self.switches += 1
        elif pred_age < self.fb_off:
            if self._ok_since is None:
                self._ok_since = now
            elif now - self._ok_since >= self.fb_hold:
                self.on = False
                self._blend_from = now
        else:
            self._ok_since = None
        if self.on:
            return self.ACC
        if self._blend_from is not None and now - self._blend_from < self.fb_blend:
            return self.BLEND
        return self.CACC

    def combine(self, a_cacc: float, a_acc: float, now: float) -> float:
        """Apply the current mode (call after update)."""
        if self.on:
            return a_acc
        if self._blend_from is not None and now - self._blend_from < self.fb_blend:
            w = (now - self._blend_from) / self.fb_blend
            return min(w * a_cacc + (1.0 - w) * a_acc, a_cacc)
        return a_cacc
