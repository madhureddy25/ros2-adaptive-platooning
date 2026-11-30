"""
rover_bridge.py - Glue between the controllers (metres, m/s, m/s^2) and the UGV rover (ticks, PWM).

  OdometryState      : ESP32 T:1001 encoder ticks (odl / odr) -> distance x, speed v, acceleration a
  AccelToPWM         : desired acceleration -> forward PWM (speed reference + feed-forward + PI)
  ClockedReceiver    : keeps the newest V2V message per sender (zero-order hold, like the twin)

The PWM map MUST be calibrated per rover. Hold a constant PWM on the floor for a few seconds and
record the steady speed from odometry for 4-5 PWM values (e.g. 30, 45, 60, 75, 90); fit
v = (PWM - pwm_deadband) / pwm_per_mps.  The default (263 PWM per m/s, deadband 10) comes from one
R1 measurement only (0.19 m/s steady at PWM 60, session log 2026-10-10); calibrate every rover.

Reverse driving is never commanded: a_des < 0 slows the speed reference to 0 and then PWM = 0.
Steering trim (IMU heading-hold) stays exactly as in p4_distance_platoon.apply_yaw_hold().
"""
from __future__ import annotations

import math
from typing import Dict, Optional

from .messages import V2VMessage


class OdometryState:
    """Turns cumulative encoder ticks into position / speed / acceleration (EMA filtered)."""

    def __init__(self, ticks_per_m: float, x0: float = 0.0, v_tau: float = 0.3, a_tau: float = 0.5) -> None:
        self.cpm = ticks_per_m
        self.x0 = x0
        self.v_tau, self.a_tau = v_tau, a_tau
        self._ticks0: Optional[float] = None
        self._x_prev: Optional[float] = None
        self._t_prev: Optional[float] = None
        self.x = x0
        self.v = 0.0
        self.a = 0.0

    def update(self, odl: float, odr: float, now: float) -> None:
        ticks = 0.5 * (float(odl) + float(odr))
        if self._ticks0 is None:
            self._ticks0 = ticks
        self.x = self.x0 + (ticks - self._ticks0) / self.cpm
        if self._t_prev is not None and now > self._t_prev:
            dt = now - self._t_prev
            v_raw = (self.x - self._x_prev) / dt
            v_new = self.v + min(1.0, dt / self.v_tau) * (v_raw - self.v)
            a_raw = (v_new - self.v) / dt
            self.a += min(1.0, dt / self.a_tau) * (a_raw - self.a)
            self.v = v_new
        self._x_prev, self._t_prev = self.x, now


class AccelToPWM:
    """a_des -> PWM.  v_ref integrates a_des (clamped to [0, v_max]); PWM = feed-forward(v_ref) +
    PI(v_ref - v_meas). The feed-forward is the calibrated speed map; the PI corrects load/battery."""

    def __init__(self, pwm_per_mps: float = 263.0, pwm_deadband: float = 10.0, kp: float = 120.0,
                 ki: float = 60.0, v_max: float = 0.35, max_pwm: int = 90, i_limit: float = 25.0,
                 stop_speed: float = 0.02) -> None:
        self.k_ff, self.deadband = pwm_per_mps, pwm_deadband
        self.kp, self.ki, self.i_limit = kp, ki, i_limit
        self.v_max, self.max_pwm, self.stop_speed = v_max, max_pwm, stop_speed
        self.v_ref = 0.0
        self._i = 0.0

    def reset(self, v_now: float = 0.0) -> None:
        self.v_ref = max(0.0, v_now)
        self._i = 0.0

    def update(self, a_des: float, v_meas: float, dt: float) -> int:
        if not math.isfinite(a_des) or dt <= 0.0:
            return 0
        self.v_ref = max(0.0, min(self.v_max, self.v_ref + a_des * dt))
        if self.v_ref <= self.stop_speed and a_des <= 0.0:
            self._i = 0.0
            return 0
        err = self.v_ref - v_meas
        self._i = max(-self.i_limit, min(self.i_limit, self._i + self.ki * err * dt))
        pwm = self.deadband + self.k_ff * self.v_ref + self.kp * err + self._i
        return int(max(0, min(self.max_pwm, round(pwm))))


class ClockedReceiver:
    """Newest message per sender, by sequence number (duplicates / out-of-order packets ignored).
    Information age = now - msg.sim_time needs the rovers' clocks synchronised (chrony/NTP on the
    Raspberry Pis, all three on the same time source). Without sync, use the receive-side age
    (time since the packet arrived) as a conservative lower bound and say so in the logs."""

    def __init__(self) -> None:
        self.latest: Dict[int, V2VMessage] = {}
        self.rx_time: Dict[int, float] = {}

    def push(self, msg: Optional[V2VMessage], now: float) -> None:
        if msg is None:
            return
        old = self.latest.get(msg.sender_id)
        if old is None or msg.sequence_number > old.sequence_number:
            self.latest[msg.sender_id] = msg
            self.rx_time[msg.sender_id] = now

    def get(self, sender_id: int) -> Optional[V2VMessage]:
        return self.latest.get(sender_id)

    def receive_age(self, sender_id: int, now: float) -> float:
        t = self.rx_time.get(sender_id)
        return math.inf if t is None else now - t
