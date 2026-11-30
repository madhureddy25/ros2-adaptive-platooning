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
                   max_pwm: int = 90, headroom: bool = False) -> Tuple[int, int]:
    if base_pwm == 0:
        return 0, 0
    trim = max(-max_steer, min(max_steer, int(round(kp * yaw_deg))))
    if base_pwm > 0:
        adj = min(base_pwm, max_pwm - abs(trim)) if headroom else base_pwm
        return max(0, min(max_pwm, adj + trim)), max(0, min(max_pwm, adj - trim))
    adj = max(base_pwm, -max_pwm + abs(trim)) if headroom else base_pwm
    return max(-max_pwm, min(0, adj + trim)), max(-max_pwm, min(0, adj - trim))
