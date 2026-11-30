#!/usr/bin/env python3
"""ADDITIVE deterministic REJOIN (leader re-entry) supervisor  --  M5 extension.

WHAT THIS IS
    The frozen M5 module (src/agents/topology.py, TopologySupervisor) handles ONE topology
    event: LEADER_DROPOUT -> elect a new leader among survivors. It has no notion of a
    dropped vehicle coming back. This module adds the inverse, missing event -- REJOIN -- as
    NEW deterministic logic. It is completely additive: it imports nothing from the frozen
    modules and does NOT modify them. The originally-frozen dropout/election path is reused
    unchanged from M5; only the genuinely new re-entry capability lives here.

    Honest framing for the thesis: leader-dropout and dynamic leader election were validated
    against the FROZEN M5. Leader re-entry is a NEW deterministic extension (this module),
    validated by its own self-test and by the CHRONO-9D integration run.

TOP-PRIORITY BOUNDARY (identical to M5)
    PRODUCES DECLARATIVE PLANS ONLY. It does NOT actuate hardware, publish ROS/Twist, call
    motors, or mutate any vehicle object. It only reads inputs and returns dataclasses.
    Deterministic and reproducible: same inputs -> same output. No LLM, no randomness.

SPEC
    A vehicle that previously left the platoon (comms lost) is a REJOIN CANDIDATE. It may be
    re-admitted to the tail (predecessor-following) only when BOTH hold:
      (1) its heartbeats have RESUMED -- heard within the miss threshold (< 3 missed beats), and
      (2) it is PHYSICALLY BEHIND the current tail vehicle by at least a clearance margin
          (so merging in behind the tail cannot cause a collision).
    On admission it becomes a follower at the tail index (position N, 0-based == len(active)),
    controller CACC, target = current tail vehicle. Until (2) holds it returns WAIT_REJOIN.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Dict, Optional


HEARTBEAT_MISS_THRESHOLD = 3          # same convention as frozen M5
DEFAULT_HEARTBEAT_PERIOD = 0.05       # 50 ms
DEFAULT_MERGE_CLEARANCE = 6.0         # m the candidate must be behind the tail before admission


@dataclass(eq=True)
class VehicleHeartbeat:
    vehicle_id: int
    role: str                         # "leader" | "follower" | "detached"
    last_heartbeat_time: float
    position_index: int               # 0 = front


@dataclass(eq=True)
class RejoinRoleChange:
    vehicle_id: int
    old_role: str
    new_role: str                     # "follower"
    new_index: int
    controller_mode: str              # "CACC"
    target_vehicle_id: Optional[int]
    detail: str


@dataclass(eq=True)
class RejoinAnomaly:
    type: str                         # "REJOIN" | "WAIT_REJOIN" | "NONE"
    candidate_vehicle_id: Optional[int]
    reason: str


@dataclass(eq=True)
class RejoinPlan:
    status: str                       # "NOMINAL" | "RECONFIGURE"
    anomaly: RejoinAnomaly
    role_changes: List[RejoinRoleChange] = field(default_factory=list)
    rationale: str = ""


class _Monitor:
    def __init__(self, period: float = DEFAULT_HEARTBEAT_PERIOD):
        self.period = period

    def missed_beats(self, last_heartbeat_time: float, now: float) -> int:
        if now <= last_heartbeat_time:
            return 0
        return int((now - last_heartbeat_time) / self.period + 1e-9)

    def is_present(self, last_heartbeat_time: float, now: float) -> bool:
        return self.missed_beats(last_heartbeat_time, now) < HEARTBEAT_MISS_THRESHOLD


class RejoinSupervisor:
    def __init__(self, period: float = DEFAULT_HEARTBEAT_PERIOD,
                 merge_clearance: float = DEFAULT_MERGE_CLEARANCE):
        self.monitor = _Monitor(period)
        self.merge_clearance = merge_clearance

    def evaluate(self,
                 active: List[VehicleHeartbeat],
                 candidate: VehicleHeartbeat,
                 positions: Dict[int, float],
                 now: float) -> RejoinPlan:
        """active   = heartbeats of the currently running platoon (>=1 vehicle)
        candidate   = the returning vehicle's heartbeat
        positions   = {vehicle_id: longitudinal x} for tail + candidate at least
        """
        # (0) empty platoon -> nothing to rejoin into
        if not active:
            return RejoinPlan(
                status="NOMINAL",
                anomaly=RejoinAnomaly("NONE", candidate.vehicle_id, "No active platoon to rejoin."),
                rationale="No active platoon present.",
            )

        # (1) heartbeats resumed?
        if not self.monitor.is_present(candidate.last_heartbeat_time, now):
            return RejoinPlan(
                status="NOMINAL",
                anomaly=RejoinAnomaly("NONE", candidate.vehicle_id,
                                      "Candidate still silent (heartbeats not resumed)."),
                rationale=f"Vehicle {candidate.vehicle_id} not heard within threshold.",
            )

        # identify current tail (largest position_index)
        tail = max(active, key=lambda hb: hb.position_index)

        # (2) is the candidate physically behind the tail by the clearance margin?
        cand_x = positions.get(candidate.vehicle_id)
        tail_x = positions.get(tail.vehicle_id)
        behind = (cand_x is not None and tail_x is not None
                  and cand_x < tail_x - self.merge_clearance)

        if not behind:
            return RejoinPlan(
                status="RECONFIGURE",
                anomaly=RejoinAnomaly("WAIT_REJOIN", candidate.vehicle_id,
                                      "Heartbeats resumed; not yet clear behind the tail."),
                rationale=(f"Vehicle {candidate.vehicle_id} present but not yet "
                           f">= {self.merge_clearance:.1f} m behind tail V{tail.vehicle_id}; hold merge."),
            )

        # (3) admit at the tail
        new_index = len(active)   # 0-based; e.g. platoon [idx0,idx1] -> candidate gets idx 2
        rc = RejoinRoleChange(
            vehicle_id=candidate.vehicle_id,
            old_role=candidate.role,
            new_role="follower",
            new_index=new_index,
            controller_mode="CACC",
            target_vehicle_id=tail.vehicle_id,
            detail=(f"Re-admitted to tail (position index {new_index}); "
                    f"CACC following vehicle {tail.vehicle_id}"),
        )
        return RejoinPlan(
            status="RECONFIGURE",
            anomaly=RejoinAnomaly("REJOIN", candidate.vehicle_id,
                                  f"Vehicle {candidate.vehicle_id} re-admitted behind tail V{tail.vehicle_id}."),
            role_changes=[rc],
            rationale=(f"Vehicle {candidate.vehicle_id} heartbeats resumed and it is "
                       f"{tail_x - cand_x:.1f} m behind tail V{tail.vehicle_id} "
                       f"(>= {self.merge_clearance:.1f} m). Admit as follower at index {new_index}, CACC."),
        )


if __name__ == "__main__":
    sup = RejoinSupervisor()
    # running platoon after dropout: V2 leader (idx0, x=300), V3 follower (idx1, x=291)
    active = [
        VehicleHeartbeat(2, "leader", 5.00, 0),
        VehicleHeartbeat(3, "follower", 5.00, 1),
    ]
    print("=== REJOIN Supervisor Self-test ===")

    # Case A: candidate silent -> NOMINAL (no rejoin)
    a = sup.evaluate(active, VehicleHeartbeat(1, "detached", 4.00, 0),
                     {1: 280.0, 3: 291.0}, now=5.00)   # last heard 1.0 s ago -> 20 missed
    assert a.status == "NOMINAL" and a.anomaly.type == "NONE", a
    print("Case A (silent candidate -> NOMINAL) passed.")

    # Case B: heartbeats back BUT candidate still ahead of / too close to tail -> WAIT_REJOIN
    b = sup.evaluate(active, VehicleHeartbeat(1, "detached", 4.99, 0),
                     {1: 295.0, 3: 291.0}, now=5.00)   # V1 ahead of tail -> not behind
    assert b.status == "RECONFIGURE" and b.anomaly.type == "WAIT_REJOIN", b
    assert not b.role_changes, b
    print("Case B (present, not yet behind -> WAIT_REJOIN) passed.")

    # Case C: heartbeats back AND clearly behind tail -> REJOIN at tail (index 2, CACC, target V3)
    c = sup.evaluate(active, VehicleHeartbeat(1, "detached", 4.99, 0),
                     {1: 280.0, 3: 291.0}, now=5.00)   # V1 11 m behind tail (>6 m)
    assert c.status == "RECONFIGURE" and c.anomaly.type == "REJOIN", c
    rc = c.role_changes[0]
    assert rc.vehicle_id == 1 and rc.new_role == "follower"
    assert rc.new_index == 2 and rc.controller_mode == "CACC" and rc.target_vehicle_id == 3, rc
    print("Case C (behind tail -> REJOIN as tail follower) passed.")
    print("Plan C:", c)

    # Case D: determinism -- shuffled active list yields the same plan
    d = sup.evaluate([active[1], active[0]], VehicleHeartbeat(1, "detached", 4.99, 0),
                     {1: 280.0, 3: 291.0}, now=5.00)
    assert d == c, "shuffled active input produced a different plan"
    print("Case D (determinism) passed.")

    print("REJOIN supervisor self-test passed.")