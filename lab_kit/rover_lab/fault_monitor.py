"""
fault_monitor.py - lift-fault monitor (Group C scenario 9A; option --lift-monitor, OFF by default). 2026-12-21.

A lifted rover's wheels keep turning while its body stays where it is held. The rover has no ground-speed sensor, so
the body's motion comes from the LiDAR:  body position = predecessor's V2V position (extrapolated to now) - clear
LiDAR gap. FOLLOWERS ONLY: replaying every real platoon run, the leader's forward LiDAR (side objects at changing
bearings, not a static wall) gave 46 false latches in 178 leader rover-runs, the followers none (257 rover-runs
with evaluable windows, 24,943 windows; tests/replay_lift_monitor.py).
Rule (10 Hz): over a 0.6 s window the wheels moved at least 0.10 m/s * window and the body moved at most 25 % of the
wheel travel (slip >= 0.75); held for 0.2 s -> latch "LIFT_FAULT". A window is not used if the body estimate was
missing in it (LiDAR invalid, V2V stale) or stepped by more than 0.06 m in one cycle (2 x the largest normal motion
per cycle: LiDAR target switch or bounce, V2V position fault). The latch is final for the run; the node hands it to
the safety layer (STOP). Real-log replay: 0 false latches, closest ratio 0.54 (threshold 0.25).

Difference from the simulation study (chrono_nine_liftfault.py, CHRONO-9A): there the supervisor saw a scenario-
supplied wheel_slip >= 0.9 and noise-free positions (|x - prev_x| <= 1 mm per 0.1 s) and detected in 0.10 s. With a
real LiDAR (in-motion gap noise ~3-4 mm on the rovers) the body motion needs a window, so detection takes ~0.6-0.8 s.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

EPS = 1e-6


@dataclass(frozen=True)
class LiftConfig:
    window: float = 0.6          # s    motion compared over this window
    v_wheel_min: float = 0.10    # m/s  wheels must turn at least this fast over the window
    body_frac: float = 0.25      # -    body moved at most this fraction of the wheel travel (slip >= 0.75)
    hold: float = 0.2            # s    condition held this long before the latch
    max_step: float = 0.06       # m    body-position step in one cycle that voids the window


class LiftMonitor:
    def __init__(self, cfg: Optional[LiftConfig] = None) -> None:
        self.cfg = cfg or LiftConfig()
        self._hist: Deque[Tuple[float, float, Optional[float]]] = deque()
        self._since: Optional[float] = None
        self.ratio: Optional[float] = None       # last |body travel| / wheel travel (None: window not evaluated)
        self.reason = ""                          # non-empty once latched

    def reset(self) -> None:
        self._hist.clear()
        self._since = None
        self.ratio = None
        self.reason = ""

    def update(self, t: float, wheel_x: float, body_x: Optional[float]) -> str:
        """t: monotonic s; wheel_x: own wheel odometry (m); body_x: LiDAR body position (m) or None. Returns the
        latch reason (empty while not latched)."""
        if self.reason:
            return self.reason
        c, h = self.cfg, self._hist
        if body_x is not None and not math.isfinite(body_x):
            body_x = None
        h.append((t, wheel_x, body_x))
        while len(h) > 2 and h[1][0] <= t - c.window + EPS:      # keep one sample at or before t - window
            h.popleft()
        self.ratio = None
        cond, dw, db, dt = False, 0.0, 0.0, 0.0
        if len(h) >= 2 and h[0][0] <= t - c.window + EPS and all(b is not None for _, _, b in h):
            steps_ok = all(abs(h[i + 1][2] - h[i][2]) <= c.max_step for i in range(len(h) - 1))
            dt = t - h[0][0]
            dw = wheel_x - h[0][1]
            db = body_x - h[0][2]
            if steps_ok and dt > 0 and dw >= c.v_wheel_min * dt:
                self.ratio = abs(db) / dw
                cond = self.ratio <= c.body_frac
        if not cond:
            self._since = None
            return ""
        if self._since is None:
            self._since = t
        if t - self._since >= c.hold - EPS:
            self.reason = f"LIFT_FAULT (wheels {dw / dt:.2f} m/s, body {db / dt:+.2f} m/s)"
        return self.reason
