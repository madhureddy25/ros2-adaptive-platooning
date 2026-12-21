"""
heading.py - IMU gyro-z heading-hold, exactly as p4_distance_platoon.py (P4 report section 5.2), plus reverse.

update_yaw_deg integrates the bias-corrected gz (positive = CCW / left) with a 0.5 deg/s deadband at 10 Hz.
apply_yaw_hold adds a differential trim of 2.5 PWM per degree, at most +-12 PWM; positive yaw trims right (L > R).
For base > 0 it is the P4 function unchanged. For base < 0 (auto-return only) the same trim formula turns the rover
back towards its start heading while reversing, and the wheels never change sign.
"""
from __future__ import annotations

import math
from typing import Any, Dict, Optional, Tuple


def update_yaw_deg(yaw_deg: float, tel: Optional[Dict[str, Any]], gyro_bias: float, dt_s: float,
                   sens: float = 16.4, deadband: float = 0.50) -> float:
    if not isinstance(tel, dict) or dt_s <= 0.0 or dt_s > 0.5:
        return yaw_deg
    try:
        gz = float(tel.get("gz"))
    except (TypeError, ValueError):
        return yaw_deg
    if not math.isfinite(gz):
        return yaw_deg
    rate = (gz - gyro_bias) / sens
    if abs(rate) <= deadband:
        return yaw_deg
    return yaw_deg + rate * dt_s


def apply_yaw_hold(base_pwm: int, yaw_deg: float, kp: float = 2.5, max_steer: int = 12,
                   max_pwm: int = 90, headroom: bool = False, i_trim: float = 0.0) -> Tuple[int, int]:
    """i_trim (2026-12-21, Group C option --yaw-ki, OFF by default): the YawIntegral output in PWM, added to the P trim
    when driving forward only. i_trim = 0 (the default) gives exactly the P4 function."""
    if base_pwm == 0:
        return 0, 0
    raw = kp * yaw_deg
    if i_trim and base_pwm > 0:
        raw += i_trim
    trim = max(-max_steer, min(max_steer, int(round(raw))))
    if base_pwm > 0:
        adj = min(base_pwm, max_pwm - abs(trim)) if headroom else base_pwm
        return max(0, min(max_pwm, adj + trim)), max(0, min(max_pwm, adj - trim))
    adj = max(base_pwm, -max_pwm + abs(trim)) if headroom else base_pwm
    return max(-max_pwm, min(0, adj + trim)), max(-max_pwm, min(0, adj - trim))


class YawIntegral:
    """Integral part of the heading hold (2026-12-21, Group C option --yaw-ki, OFF by default: ki = 0).

    Why: the P-only hold needs a steady yaw error to make the steady wheel difference a rover needs to drive straight
    (R2: PWM L - R ~ +4...+12 -> +1.0...+1.8 deg held, results log 2026-12-21 "T6 run 3"). The I term learns that
    difference, so the yaw error goes to ~0. It cannot fix a wrong reference (start angle, gyro-bias error).
    Rules: integrates only while moving forward in RUN; I limited to +-i_max PWM; no further integration while the
    total trim is saturated in the same direction (anti-windup); reset() at START (yaw = 0 there)."""

    def __init__(self, ki: float = 0.0, i_max: float = 8.0) -> None:
        self.ki, self.i_max = float(ki), float(i_max)       # ki in PWM per (deg * s)
        self.value = 0.0                                    # I trim in PWM

    def reset(self) -> None:
        self.value = 0.0

    def update(self, yaw_deg: float, dt: float, moving: bool, p_trim: float, max_steer: float) -> float:
        if self.ki <= 0.0 or not moving or not (0.0 < dt <= 0.5) or not math.isfinite(yaw_deg):
            return self.value
        total = p_trim + self.value
        if abs(total) >= max_steer and yaw_deg * total > 0.0:
            return self.value
        self.value = max(-self.i_max, min(self.i_max, self.value + self.ki * yaw_deg * dt))
        return self.value
