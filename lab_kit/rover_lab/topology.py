"""
topology.py - leader election for the rovers (Group C scenarios 1 / 5 / 6). OFF unless --election on.

Port of original_sim_code/src_agents/topology.py (M5.3a TopologySupervisor), same two rules:
  * a vehicle is LOST after HEARTBEAT_MISS_THRESHOLD (3) consecutive missed heartbeats;
  * the front-most SURVIVOR becomes leader, every other survivor follows the vehicle ahead of it.
Rover adaptation:
  * heartbeat = the rover's own V2V STATE packet (10 Hz, period 0.10 s instead of the simulation's 0.05 s), so
    "3 missed" = no packet accepted for 3 x 0.10 s + 0.05 s scheduling allowance = 0.35 s (receive age, on the
    receiver's clock, so clock-sync errors do not matter);
  * every rover decides on its own data (no extra handshake): the rover that finds every vehicle AHEAD of it lost
    PROMOTES itself and raises the topology epoch; a rover behind it RETARGETS to the front-most survivor at once
    and ADOPTS the epoch when the new leader's packet arrives (V2VLink then drops older-epoch packets);
  * LOST is sticky: a vehicle that comes back after it was declared lost stays out (no thrashing on flapping links;
    rejoin is a separate, explicit procedure);
  * a promotion is refused unless the LiDAR is valid and fresh - without it the rover stays a follower and the
    safety layer's V2V data-age stop (0.60 s) acts as before.
Plain logic, no I/O: the node feeds it receive ages and the newest announcement of every peer each cycle.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence

HEARTBEAT_MISS_THRESHOLD = 3          # as the simulation
V2V_PERIOD_S = 0.10                   # rover V2V rate 10 Hz
JITTER_ALLOWANCE_S = 0.05


@dataclass(frozen=True)
class ElectionConfig:
    period: float = V2V_PERIOD_S
    miss_threshold: int = HEARTBEAT_MISS_THRESHOLD
    jitter_allowance: float = JITTER_ALLOWANCE_S

    @property
    def lost_after(self) -> float:
        """Receive age (s) at which a vehicle counts as lost: 0.35 s with the defaults."""
        return self.miss_threshold * self.period + self.jitter_allowance

    def missed_beats(self, rx_age: float) -> int:
        if not math.isfinite(rx_age):
            return 10 ** 6
        return max(0, int(rx_age / self.period + 1e-9))


@dataclass(frozen=True)
class Announcement:
    """What a peer's newest accepted packet says about the topology."""
    epoch: int
    leader_id: Optional[int]


@dataclass(frozen=True)
class Decision:
    event: str                       # NONE / PROMOTE / RETARGET / ADOPT / DEPOSED / PROMOTE_REFUSED
    leader_id: int
    epoch: int
    detail: Dict[str, object] = field(default_factory=dict)


class ElectionAgent:
    """One per rover. ids: 0 = front (R1). Call update() once per RUN cycle."""

    def __init__(self, my_id: int, ids: Sequence[int], cfg: ElectionConfig = ElectionConfig()) -> None:
        self.me = my_id
        self.ids = sorted(set(ids) | {my_id})
        self.cfg = cfg
        self.leader_id = min(self.ids)
        self.epoch = 0
        self.lost: set = set()
        self.deposed = False
        self._refused_logged = False

    @property
    def is_leader(self) -> bool:
        return self.leader_id == self.me and not self.deposed

    def front_survivor(self) -> int:
        return min(i for i in self.ids if i not in self.lost)

    def update(self, rx_age: Callable[[int], float], ann: Dict[int, Announcement],
               lidar_ok: bool = True) -> Decision:
        cfg = self.cfg
        # 1. adopt a newer epoch announced by a peer (the new leader's own packet, or a rover that adopted it)
        newer = [(a.epoch, sid, a.leader_id) for sid, a in ann.items()
                 if a is not None and a.epoch > self.epoch and a.leader_id is not None and a.leader_id != self.me]
        if newer:
            ep, sid, ldr = max(newer)
            if self.leader_id == self.me:          # somebody else leads a newer platoon: this rover was replaced
                self.deposed = True
                return Decision("DEPOSED", ldr, self.epoch, dict(by=ldr, newer_epoch=ep, via=sid))
            self.epoch, self.leader_id = ep, ldr
            self.lost |= {i for i in self.ids if i < ldr}
            return Decision("ADOPT", ldr, ep, dict(via=sid))
        if self.deposed:
            return Decision("NONE", self.leader_id, self.epoch)
        # 2. heartbeats of the vehicles AHEAD of this rover (the only ones that can be its leader)
        ahead = [i for i in self.ids if i < self.me and i not in self.lost]
        newly = []
        for i in ahead:
            age = rx_age(i)
            if age > cfg.lost_after:
                newly.append((i, age))
        if not newly:
            return Decision("NONE", self.leader_id, self.epoch)
        front = self.front_survivor_with(newly)
        detail = dict(lost=[i for i, _ in newly], rx_age={i: round(a, 3) for i, a in newly},
                      missed={i: cfg.missed_beats(a) for i, a in newly}, lost_after=cfg.lost_after)
        if front == self.me:
            if not lidar_ok:                       # no promotion without a working LiDAR: the data-age stop decides
                if not self._refused_logged:
                    self._refused_logged = True
                    return Decision("PROMOTE_REFUSED", self.leader_id, self.epoch, dict(detail, why="lidar"))
                return Decision("NONE", self.leader_id, self.epoch)
            self.lost |= {i for i, _ in newly}
            self.epoch += 1
            self.leader_id = self.me
            return Decision("PROMOTE", self.me, self.epoch, detail)
        self.lost |= {i for i, _ in newly}
        if front != self.leader_id:
            self.leader_id = front
            return Decision("RETARGET", front, self.epoch, detail)
        return Decision("NONE", self.leader_id, self.epoch, detail)

    def front_survivor_with(self, newly: List[tuple]) -> int:
        gone = self.lost | {i for i, _ in newly}
        return min(i for i in self.ids if i not in gone)


def promoted_lane_end(distance: float, position_index: int, d0: float) -> float:
    """Where a promoted leader must be at rest (common x frame, clear-gap convention): the original leader stops at
    `distance`, the rover k places behind it d0 per place further back, so the platoon ends at its standstill gaps."""
    return distance - position_index * d0
