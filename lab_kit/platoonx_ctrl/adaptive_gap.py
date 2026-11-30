"""
adaptive_gap.py - Information-age adaptive time gap (CHRONO-6 supervisor, the thesis contribution).

Law (identical to chrono_six_adaptive.py, per follower, on the age of the predecessor packet):
    ia_mean  = EMA(info_age, tau = IA_EMA_TAU)            sustained channel condition
    ia_peak  = max(info_age over the last PEAK_WIN_S)     worst recent hold
    h_target = clamp(H0 + KGAIN * (ia_mean - S0), H0, HMAX)
    if ia_peak > PEAK_THRESH:  h_target = HMAX            safety override -> widest gap
    h        = rate_limit(h_target, HDOT_MAX)             no gap jumps -> no a_des spikes

The simulation ran at a fixed 2 ms step. Here the EMA weight and the rate limit use the real
loop dt, and the peak window is time-based, so the same parameters work at the rovers' 10 Hz.
"""
from __future__ import annotations

import math
from collections import deque


class AdaptiveTimeGap:
    def __init__(self, h0: float = 0.5, hmax: float = 1.2, s0: float = 0.10, kgain: float = 7.0,
                 peak_thresh: float = 0.25, hdot_max: float = 0.20, ema_tau: float = 1.0,
                 peak_win_s: float = 1.0, adapt: bool = True) -> None:
        self.h0, self.hmax, self.s0, self.kgain = h0, hmax, s0, kgain
        self.peak_thresh, self.hdot_max = peak_thresh, hdot_max
        self.ema_tau, self.peak_win_s, self.adapt = ema_tau, peak_win_s, adapt
        self.h = h0
        self.ia_mean = 0.0
        self._win: deque = deque()          # (t, age)

    def reset(self) -> None:
        self.h = self.h0
        self.ia_mean = 0.0
        self._win.clear()

    def update(self, age: float, now: float, dt: float) -> float:
        """Feed the current predecessor information age (s); returns the time gap to use (s)."""
        if not math.isfinite(age):          # nothing received yet / link dark -> treat as very old
            age = 10.0
        a = min(1.0, max(0.0, dt / self.ema_tau))
        self.ia_mean = (1.0 - a) * self.ia_mean + a * age
        self._win.append((now, age))
        while self._win and now - self._win[0][0] > self.peak_win_s:
            self._win.popleft()
        ia_peak = max(x[1] for x in self._win)
        if not self.adapt:
            self.h = self.h0
            return self.h
        h_t = max(self.h0, min(self.hmax, self.h0 + self.kgain * (self.ia_mean - self.s0)))
        if ia_peak > self.peak_thresh:
            h_t = self.hmax
        dh = max(-self.hdot_max * dt, min(self.hdot_max * dt, h_t - self.h))
        self.h += dh
        return self.h
