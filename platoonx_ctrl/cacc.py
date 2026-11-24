"""
cacc.py - Baseline constant time-gap CACC (the FROZEN M2 law, src/cacc_controller.py).

Control law (unchanged from the simulation):
    desired_gap  = d0 + h * v_ego
    actual_gap   = (x_pred - x_ego) - L
    e            = actual_gap - desired_gap
    a_des        = k_p * e + k_d * (v_pred - v_ego) + k_ff * a_leader     (feed-forward optional)
    a_des        = clamp(a_des, a_min, a_max)
    no predecessor message  ->  a_des = 0

Only change for the rovers: the throttle mapping of the simulation (mass / wheel radius / torque)
is not used; the rover bridge (rover_bridge.py) turns a_des into PWM.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from .messages import EgoState, V2VMessage


@dataclass
class ControlCommand:
    desired_acceleration: float


class CACCController:
    def __init__(self, time_gap: float = 0.5, standstill_distance: float = 0.3,
                 vehicle_length: float = 0.30, k_ff: float = 1.0, k_p: float = 0.4,
                 k_d: float = 0.7, max_accel: float = 3.0, min_accel: float = -4.0,
                 feedforward_enabled: bool = True) -> None:
        if time_gap <= 0:
            raise ValueError("time_gap must be positive")
        if standstill_distance < 0:
            raise ValueError("standstill_distance must be non-negative")
        if vehicle_length < 0:
            raise ValueError("vehicle_length must be non-negative (use 0 in the clear-gap frame)")
        if max_accel < min_accel:
            raise ValueError("max_accel must be >= min_accel")
        self.time_gap = time_gap
        self.standstill_distance = standstill_distance
        self.vehicle_length = vehicle_length
        self.k_ff = k_ff
        self.k_p = k_p
        self.k_d = k_d
        self.max_accel = max_accel
        self.min_accel = min_accel
        self.feedforward_enabled = feedforward_enabled

    def compute(self, ego: EgoState, predecessor_msg: Optional[V2VMessage],
                leader_msg: Optional[V2VMessage]) -> ControlCommand:
        if predecessor_msg is None:
            a_des = 0.0
        else:
            desired_gap = self.standstill_distance + self.time_gap * ego.v
            actual_gap = (predecessor_msg.x - ego.x) - self.vehicle_length
            spacing_error = actual_gap - desired_gap
            rel_velocity = predecessor_msg.velocity - ego.v
            a_des = self.k_p * spacing_error + self.k_d * rel_velocity
            if self.feedforward_enabled and leader_msg is not None:
                a_des += self.k_ff * leader_msg.acceleration
        a_des = max(self.min_accel, min(self.max_accel, a_des))
        return ControlCommand(desired_acceleration=a_des)
