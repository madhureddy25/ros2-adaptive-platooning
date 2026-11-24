"""
messages.py - V2V message, ego state and delay compensation (pure Python, no Chrono).

Same fields as src/v2v_network.V2VMessage used in every simulation campaign, so the control
laws see exactly the inputs they were validated with.

Position convention on the rovers ("clear-gap frame"):
    Choose positions so that  x_pred - x_ego  equals the CLEAR (bumper-to-bumper) gap and set
    vehicle_length = 0 in the controllers. At start-up:
        x_leader_0   = 0.0
        x_follower_0 = x_predecessor_0 - lidar_gap_0
    and afterwards  x = x_0 + odometry_distance.  This is the same quantity P4 already computes
    (gap = initial_gap + predecessor_distance - own_distance), just expressed as positions.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, asdict
from typing import Optional


@dataclass
class V2VMessage:
    sender_id: int
    sequence_number: int
    sim_time: float          # time the sender sampled its state (s). On rovers: sender's clock.
    x: float                 # position (m) in the shared clear-gap frame
    velocity: float          # m/s
    acceleration: float      # m/s^2 (filtered)

    def to_bytes(self) -> bytes:
        """UDP payload (JSON)."""
        return json.dumps({"type": "STATE", **asdict(self)}).encode("utf-8")

    @staticmethod
    def from_bytes(payload: bytes) -> Optional["V2VMessage"]:
        try:
            d = json.loads(payload.decode("utf-8"))
            if d.get("type") != "STATE":
                return None
            m = V2VMessage(int(d["sender_id"]), int(d["sequence_number"]), float(d["sim_time"]),
                           float(d["x"]), float(d["velocity"]), float(d["acceleration"]))
            if not all(math.isfinite(v) for v in (m.sim_time, m.x, m.velocity, m.acceleration)):
                return None
            return m
        except Exception:
            return None


@dataclass
class EgoState:
    x: float                 # m (same frame as the messages)
    v: float                 # m/s
    a: float                 # m/s^2 (filtered measured acceleration)


def info_age(msg: Optional[V2VMessage], now: float) -> float:
    """Age of the newest usable message (s). inf if nothing has been received yet."""
    if msg is None:
        return math.inf
    return max(0.0, now - msg.sim_time)


def compensate(m: Optional[V2VMessage], now: float) -> Optional[V2VMessage]:
    """DELAY COMPENSATION (CHRONO-6B, identical maths to chrono_six_adaptive.compensate):
    extrapolate a stale packet forward to 'now' with its reported velocity and acceleration.
    sim_time is kept, so the information age of the packet is still known downstream."""
    if m is None:
        return None
    ia = now - m.sim_time
    x_corr = m.x + m.velocity * ia + 0.5 * m.acceleration * ia * ia
    v_corr = m.velocity + m.acceleration * ia
    return V2VMessage(m.sender_id, m.sequence_number, m.sim_time, x_corr, v_corr, m.acceleration)


def with_acceleration(m: V2VMessage, a: float) -> V2VMessage:
    """Copy of m with a different acceleration field (used by the feed-forward trust fade)."""
    return V2VMessage(m.sender_id, m.sequence_number, m.sim_time, m.x, m.velocity, a)
