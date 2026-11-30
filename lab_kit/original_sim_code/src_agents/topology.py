"""Phase 1, Step 5, increment M5.3a: DETERMINISTIC leader-dropout (leader-election) logic.

This is the deterministic foundation the later CrewAI Topology Control Agent (M5.3b) will
reason over. NO LLM here. This module is completely additive; it imports nothing from the
frozen modules and works purely on plain heartbeat timing passed in by the caller.

TOP-PRIORITY BOUNDARY:
    This module PRODUCES DECLARATIVE PLANS ONLY. It does NOT actuate hardware, publish
    ROS/Twist, call motors, or mutate any vehicle object. It only reads inputs and returns
    dataclasses. Deterministic and reproducible: same inputs -> same output. No LLM, no
    randomness.

Spec (from the project design doc): a CACC platoon uses a Predecessor-Following topology.
Every 20-50 ms vehicles exchange heartbeat packets via V2V. If a follower misses THREE
consecutive heartbeats from its leader, a Leader Election Protocol is triggered: the next
surviving vehicle assumes the leader role (index 0), switches its controller from CACC
(spacing control) to PURE_PURSUIT (velocity/path control), and the vehicle behind it updates
its target reference to follow the new leader.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional


HEARTBEAT_MISS_THRESHOLD = 3          # missed consecutive beats before election
DEFAULT_HEARTBEAT_PERIOD = 0.05       # seconds (50 ms), used to convert age -> missed count


@dataclass(eq=True)
class VehicleHeartbeat:
    vehicle_id: int
    role: str  # "leader" | "follower"
    last_heartbeat_time: float  # sim seconds when its predecessor/leader was last heard
    position_index: int  # 0 = front


@dataclass(eq=True)
class HeartbeatMonitor:
    period: float = DEFAULT_HEARTBEAT_PERIOD

    def missed_beats(self, last_heartbeat_time: float, now: float) -> int:
        """Deterministic: floor((now - last_heartbeat_time) / period); never negative.

        A small epsilon is added before the floor so that exact integer multiples of the
        heartbeat period (e.g. age == 3 * 0.05 == 0.15) land on the correct beat count despite
        binary floating-point representation error (0.15 / 0.05 == 2.9999...).
        """
        if now <= last_heartbeat_time:
            return 0
        _EPS = 1e-9
        return int((now - last_heartbeat_time) / self.period + _EPS)

    def is_dropped(self, last_heartbeat_time: float, now: float) -> bool:
        """True when missed_beats >= HEARTBEAT_MISS_THRESHOLD."""
        return self.missed_beats(last_heartbeat_time, now) >= HEARTBEAT_MISS_THRESHOLD


@dataclass(eq=True)
class TopologyAnomaly:
    type: str  # "LEADER_DROPOUT" | "NONE"
    dropped_vehicle_id: Optional[int]
    reason: str


@dataclass(eq=True)
class RoleChange:
    vehicle_id: int
    old_role: str
    new_role: str
    new_index: int
    controller_mode: str  # "CACC" | "PURE_PURSUIT"
    target_vehicle_id: Optional[int]
    detail: str


@dataclass(eq=True)
class TopologyPlan:
    status: str  # "NOMINAL" | "RECONFIGURE"
    anomaly: TopologyAnomaly
    role_changes: List[RoleChange]
    new_leader_id: Optional[int]
    rationale: str


class TopologySupervisor:
    def __init__(self, period: float = DEFAULT_HEARTBEAT_PERIOD):
        self.monitor = HeartbeatMonitor(period)

    def evaluate(self, heartbeats: List[VehicleHeartbeat], now: float) -> TopologyPlan:
        # 1. Sort heartbeats by position_index ascending (0 = front)
        sorted_hb = sorted(heartbeats, key=lambda hb: hb.position_index)

        # 2. Identify the current leader
        leader_candidates = [hb for hb in sorted_hb if hb.role == "leader"]
        if leader_candidates:
            current_leader = leader_candidates[0]
        elif sorted_hb:
            current_leader = sorted_hb[0]
        else:
            # Empty heartbeats
            return TopologyPlan(
                status="NOMINAL",
                anomaly=TopologyAnomaly(type="NONE", dropped_vehicle_id=None, reason="No vehicles in platoon"),
                role_changes=[],
                new_leader_id=None,
                rationale="No vehicles present; nominal topology.",
            )

        leader_dropped = self.monitor.is_dropped(current_leader.last_heartbeat_time, now)

        if not leader_dropped:
            return TopologyPlan(
                status="NOMINAL",
                anomaly=TopologyAnomaly(type="NONE", dropped_vehicle_id=None, reason="Leader heard recently"),
                role_changes=[],
                new_leader_id=current_leader.vehicle_id,
                rationale=f"Leader {current_leader.vehicle_id} heard within threshold.",
            )

        # 3. LEADER_DROPOUT: leader election among survivors
        survivors = [hb for hb in sorted_hb if hb.vehicle_id != current_leader.vehicle_id]
        if not survivors:
            return TopologyPlan(
                status="RECONFIGURE",
                anomaly=TopologyAnomaly(
                    type="LEADER_DROPOUT",
                    dropped_vehicle_id=current_leader.vehicle_id,
                    reason=f"Leader {current_leader.vehicle_id} dropped; no other vehicles.",
                ),
                role_changes=[],
                new_leader_id=None,
                rationale=f"Leader {current_leader.vehicle_id} dropped and no survivors.",
            )

        survivors_sorted = sorted(survivors, key=lambda hb: hb.position_index)
        new_leader = survivors_sorted[0]
        new_leader_id = new_leader.vehicle_id

        role_changes: List[RoleChange] = []

        # New leader: follower -> leader, index 0, PURE_PURSUIT, no target
        role_changes.append(RoleChange(
            vehicle_id=new_leader_id,
            old_role=new_leader.role,
            new_role="leader",
            new_index=0,
            controller_mode="PURE_PURSUIT",
            target_vehicle_id=None,
            detail=f"Promoted from follower to leader due to dropout of vehicle {current_leader.vehicle_id}",
        ))

        # Remaining survivors: follower/CACC, re-indexed, retargeting the vehicle ahead
        for i in range(1, len(survivors_sorted)):
            hb = survivors_sorted[i]
            target_id = survivors_sorted[i - 1].vehicle_id
            role_changes.append(RoleChange(
                vehicle_id=hb.vehicle_id,
                old_role=hb.role,
                new_role="follower",
                new_index=i,
                controller_mode="CACC",
                target_vehicle_id=target_id,
                detail=f"Retarget to follow vehicle {target_id}",
            ))

        rationale = (
            f"Leader {current_leader.vehicle_id} dropped (missed "
            f"{self.monitor.missed_beats(current_leader.last_heartbeat_time, now)} heartbeats). "
            f"Elected new leader {new_leader_id} (original position_index {new_leader.position_index})."
        )

        return TopologyPlan(
            status="RECONFIGURE",
            anomaly=TopologyAnomaly(
                type="LEADER_DROPOUT",
                dropped_vehicle_id=current_leader.vehicle_id,
                reason=f"Leader {current_leader.vehicle_id} missed >= {HEARTBEAT_MISS_THRESHOLD} heartbeats",
            ),
            role_changes=role_changes,
            new_leader_id=new_leader_id,
            rationale=rationale,
        )


if __name__ == "__main__":
    sup = TopologySupervisor()
    print("=== M5.3a Topology Supervisor Self-test ===")

    # Case A (nominal): leader (idx0) heard 0.01 s ago at now=1.0 (< 3 beats)
    hb_a = [
        VehicleHeartbeat(1, "leader", 0.99, 0),
        VehicleHeartbeat(2, "follower", 0.99, 1),
        VehicleHeartbeat(3, "follower", 0.99, 2),
    ]
    plan_a = sup.evaluate(hb_a, now=1.0)
    assert plan_a.status == "NOMINAL", plan_a.status
    assert plan_a.anomaly.type == "NONE", plan_a.anomaly.type
    assert plan_a.new_leader_id == 1, plan_a.new_leader_id
    assert len(plan_a.role_changes) == 0, plan_a.role_changes
    print("Case A (nominal) passed.")

    # Case B (leader dropout): leader last heard at t=0.0, now=1.0 -> missed=20 >= 3
    hb_b = [
        VehicleHeartbeat(1, "leader", 0.0, 0),
        VehicleHeartbeat(2, "follower", 0.99, 1),
        VehicleHeartbeat(3, "follower", 0.99, 2),
    ]
    plan_b = sup.evaluate(hb_b, now=1.0)
    assert plan_b.status == "RECONFIGURE", plan_b.status
    assert plan_b.anomaly.type == "LEADER_DROPOUT", plan_b.anomaly.type
    assert plan_b.anomaly.dropped_vehicle_id == 1, plan_b.anomaly.dropped_vehicle_id
    assert plan_b.new_leader_id == 2, plan_b.new_leader_id
    lc = next(rc for rc in plan_b.role_changes if rc.vehicle_id == 2)
    assert lc.old_role == "follower" and lc.new_role == "leader"
    assert lc.new_index == 0 and lc.controller_mode == "PURE_PURSUIT"
    assert lc.target_vehicle_id is None
    fc = next(rc for rc in plan_b.role_changes if rc.vehicle_id == 3)
    assert fc.new_role == "follower" and fc.new_index == 1
    assert fc.controller_mode == "CACC" and fc.target_vehicle_id == 2
    print("Case B (leader dropout) passed.")
    print("Plan B:", plan_b)

    # Case C (ordering robustness): same as B but shuffled -> value-equal plan
    hb_c = [hb_b[2], hb_b[0], hb_b[1]]
    plan_c = sup.evaluate(hb_c, now=1.0)
    assert plan_c == plan_b, "shuffled input produced a different plan"
    print("Case C (ordering robustness) passed.")

    # Case D (boundary): exactly 3 beats -> RECONFIGURE; just under -> NOMINAL
    hb_d = [
        VehicleHeartbeat(1, "leader", 0.0, 0),
        VehicleHeartbeat(2, "follower", 0.0, 1),
        VehicleHeartbeat(3, "follower", 0.0, 2),
    ]
    plan_d1 = sup.evaluate(hb_d, now=0.15)   # age 0.15 -> exactly 3 beats
    assert plan_d1.status == "RECONFIGURE", plan_d1.status
    plan_d2 = sup.evaluate(hb_d, now=0.149)  # age 0.149 -> 2 beats
    assert plan_d2.status == "NOMINAL", plan_d2.status
    print("Case D (boundary) passed.")

    print("M5.3a self-test passed.")