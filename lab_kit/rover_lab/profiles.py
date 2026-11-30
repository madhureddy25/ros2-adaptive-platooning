"""
profiles.py - what the leader (or a solo rover) does after START.

target(t, x, v) -> (kind, value, phase)
    kind "v"   : speed target (m/s) for LeaderController (link-aware speed cap) -> AccelToPWM
    kind "a"   : acceleration command (m/s^2) straight to AccelToPWM (T1 steps, T2 commanded brake)
    kind "pwm" : PWM straight to the safety layer (C5 calibration, T2 PWM cut, bench hold)
Every speed profile is limited by a distance governor, v <= sqrt(2 a_stop (D - x)), so the rover is at rest at the
end of the lane (D = --distance, measured from the leader's start). finished(v) is True once the last phase is
reached and the rover has been still for 1 s.

Platoon profiles (plan C7):   cruise | dip | stopgo | brake | blackout-brake
Single-rover test profiles:   pwmsteps (C5 PWM map) | breakaway (C5 deadband) | asteps (T1 lag) |
                              brake (T2a commanded a_min) | cutstop (T2b PWM cut) | hold (T0 / T10 bench, wheels clear)
"""
from __future__ import annotations

import math
import random
from typing import List, Optional, Sequence, Tuple

PROFILES = ["cruise", "dip", "stopgo", "brake", "blackout-brake", "pwmsteps", "breakaway", "asteps", "cutstop",
            "hold", "idle"]


class Profile:
    def __init__(self, name: str = "cruise", v_cruise: float = 0.22, distance: float = 3.5, a_up: float = 0.10,
                 a_stop: float = 0.15, dip_at: float = 6.0, dip_v: float = 0.10, dip_rate: float = 0.10,
                 dip_hold: float = 2.0, brake_at: float = 8.0, brake_decel: float = -0.60, hold_pwm: int = 40,
                 pwm_levels: Sequence[int] = (30, 45, 60, 75, 90), step_s: float = 3.0, seed: int = 0,
                 steps_amp: Sequence[float] = (0.06, 0.12), steps_hold: float = 1.0, v_lo: float = 0.10,
                 v_hi: float = 0.22, duration: float = 60.0) -> None:
        # T1 speed band 0.10-0.22 m/s: above ~0.28 m/s the P4 PWM cap (90) saturates the drive and a saturated
        # actuator is not a first-order lag (the fit collapses); below ~0.08 m/s the motor deadband takes over.
        if name not in PROFILES:
            raise ValueError(f"profile must be one of {PROFILES}")
        self.name = name
        self.vc, self.D = v_cruise, distance
        self.a_up, self.a_stop = a_up, a_stop
        self.dip_at, self.dip_v, self.dip_rate, self.dip_hold = dip_at, dip_v, dip_rate, dip_hold
        self.brake_at, self.brake_decel = brake_at, brake_decel
        self.hold_pwm = int(hold_pwm)
        self.levels: List[int] = [int(p) for p in pwm_levels]
        self.step_s = step_s
        self.rng = random.Random(seed)
        self.amp = list(steps_amp)
        self.steps_hold = steps_hold
        self.v_lo, self.v_hi = v_lo, v_hi
        self.duration = duration
        self.final = False
        self._still_since: Optional[float] = None
        self._a_step = 0.0
        self._t_step = -1e9
        self._braked = False
        self.moved_pwm: Optional[int] = None

    # ---------------------------------------------------------------- helpers
    def _gov(self, x: float) -> float:
        room = self.D - x
        return 0.0 if room <= 0.02 else math.sqrt(2.0 * self.a_stop * room)

    def _ramp(self, t: float) -> float:
        return min(self.vc, self.a_up * t)

    def _dip(self, t: float) -> float:
        dv = self.vc - self.dip_v
        t1 = self.dip_at
        t2 = t1 + dv / self.dip_rate
        t3 = t2 + self.dip_hold
        t4 = t3 + dv / self.dip_rate
        if t < t1:
            return self._ramp(t)
        if t < t2:
            return self.vc - self.dip_rate * (t - t1)
        if t < t3:
            return self.dip_v
        if t < t4:
            return self.dip_v + self.dip_rate * (t - t3)
        return self.vc

    def _stopgo(self, t: float) -> float:
        t1 = self.dip_at
        t2 = t1 + self.vc / self.dip_rate
        t3 = t2 + self.dip_hold
        if t < t1:
            return self._ramp(t)
        if t < t2:
            return max(0.0, self.vc - self.dip_rate * (t - t1))
        if t < t3:
            return 0.0
        return min(self.vc, self.dip_rate * (t - t3))

    # ---------------------------------------------------------------- main
    def target(self, t: float, x: float, v: float) -> Tuple[str, float, str]:
        n = self.name
        if t >= self.duration:
            self.final = True
            if n in ("pwmsteps", "breakaway", "cutstop", "hold"):
                return "pwm", 0, "timeout"
            return "v", 0.0, "timeout"
        if n == "idle":
            self.final = True
            return "v", 0.0, "idle"
        if n in ("cruise", "dip", "stopgo"):
            vp = self._ramp(t) if n == "cruise" else (self._dip(t) if n == "dip" else self._stopgo(t))
            vg = self._gov(x)
            if vg <= 1e-6 or (vg < vp and vg < 0.02):
                self.final = True
            return "v", min(vp, vg), ("stop" if vg < vp else ("dip" if n != "cruise" and t >= self.dip_at else "run"))
        if n in ("brake", "blackout-brake"):
            if t < self.brake_at and not self._braked:
                vg = self._gov(x)
                if vg < 0.02:
                    self.final = True
                return "v", min(self._ramp(t), vg), "cruise"
            self._braked = True
            if v > 0.01:
                return "a", self.brake_decel, "brake"
            self.final = True
            return "v", 0.0, "stopped"
        if n == "pwmsteps":
            k = int(t // self.step_s)
            if k >= len(self.levels) or self.D - x < 0.25:
                self.final = True
                return "pwm", 0, "end"
            return "pwm", self.levels[k], f"pwm{self.levels[k]}"
        if n == "breakaway":
            if self.moved_pwm is not None or self.D - x < 0.25:
                self.final = True
                return "pwm", 0, "end"
            p = 6 + 2 * int(t // 0.5)
            if v > 0.03:
                self.moved_pwm = p
                self.final = True
                return "pwm", 0, "moved"
            return "pwm", min(p, 60), f"pwm{p}"
        if n == "cutstop":
            if t < self.brake_at and self.D - x > 0.4 and not self._braked:
                vg = self._gov(x)
                return "v", min(self._ramp(t), vg), "cruise"
            self._braked = True
            self.final = v <= 0.01
            return "pwm", 0, "cut"
        if n == "hold":
            return "pwm", self.hold_pwm, "hold"
        if n == "asteps":
            room = self.D - x
            if room < 0.10 + v * v / (2 * 0.3) or self._braked:
                self._braked = True
                if v > 0.01:
                    return "a", -0.30, "end"
                self.final = True
                return "a", -0.30, "end"
            if t < 2.0:
                return "a", 0.10, "ramp"
            if t - self._t_step >= self.steps_hold:
                self._t_step = t
                a = self.rng.choice(self.amp) * self.rng.choice((-1.0, 1.0))
                if v < self.v_lo:
                    a = abs(a)
                elif v > self.v_hi:
                    a = -abs(a)
                self._a_step = a
            return "a", self._a_step, "steps"
        raise ValueError(n)

    def finished(self, v: float, now: float) -> bool:
        if not self.final:
            self._still_since = None
            return False
        if abs(v) > 0.01:
            self._still_since = None
            return False
        if self._still_since is None:
            self._still_since = now
        return now - self._still_since >= 1.0
