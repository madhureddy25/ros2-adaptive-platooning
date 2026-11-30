"""Phase 1, Module 4 (M4): Deterministic LangGraph Supervisor for UGV platoon fault recovery.

This module implements a deterministic state graph that maps live vehicle telemetry to
structured recovery decisions. No LLM is used; decisions are based purely on threshold
logic. The graph accesses engineering documents only via a KnowledgeBase instance's
.query() method for supporting evidence (RAG).

Dependencies:
    - langgraph (deterministic state graph)
      Install line: pip install langgraph

If langgraph cannot be imported, a clear ImportError is raised instructing the user to
install it.

Safety boundary:
    RecoveryAction objects are declarative decisions ONLY. This module does not publish ROS
    commands, call motor APIs, send Twist messages, modify vehicle state, or actuate
    hardware. It only returns a RecoveryDecision. Execution belongs to a separate control
    layer.

Public API:
    class PlatoonSupervisor:
        def __init__(self, knowledge_base: object | None = None) -> None: ...
        def run(self, telemetry: list[VehicleTelemetry]) -> RecoveryDecision: ...

The supervisor is completely additive and does not modify existing files (M1/M2/M3).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, TypedDict

try:
    from langgraph.graph import StateGraph, END
except ImportError as exc:  # pragma: no cover - defensive
    raise ImportError(
        "langgraph is required for M4. Install it with: pip install langgraph"
    ) from exc


# ----------------------------------------------------------------------
# Named constants for anomaly detection thresholds
# ----------------------------------------------------------------------
WHEEL_SLIP_THRESHOLD = 0.9
MAX_BODY_MOTION_WHILE_SLIPPING = 0.001  # metres


# ----------------------------------------------------------------------
# Data models (value-equality via dataclass)
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class VehicleTelemetry:
    vehicle_id: int
    role: str  # "leader" | "follower"
    x: float
    velocity: float
    acceleration: float
    wheel_slip: float
    is_lifted: bool
    prev_x: float


@dataclass(frozen=True)
class Anomaly:
    type: str  # "LIFT_FAULT" | "UNKNOWN_FAULT" | "NONE"
    vehicle_id: Optional[int]
    reason: str


@dataclass(frozen=True)
class RecoveryAction:
    vehicle_id: int
    command: str  # "EMERGENCY_STOP" | "SWITCH_CACC_TO_ACC"
    detail: str


@dataclass(frozen=True)
class RecoveryDecision:
    status: str  # "NOMINAL" | "RECOVERY"
    anomaly: Anomaly
    actions: List[RecoveryAction] = field(default_factory=list)
    evidence: List[dict] = field(default_factory=list)  # Raw dicts from KnowledgeBase.query()
    rationale: str = ""


# ----------------------------------------------------------------------
# Internal state for the LangGraph
# ----------------------------------------------------------------------
class SupervisorState(TypedDict):
    telemetry: List[VehicleTelemetry]
    anomaly: Anomaly
    evidence: List[dict]
    decision: RecoveryDecision


# ----------------------------------------------------------------------
# PlatoonSupervisor implementation
# ----------------------------------------------------------------------
class PlatoonSupervisor:
    def __init__(self, knowledge_base: object | None = None) -> None:
        """Compile the deterministic state graph.

        Args:
            knowledge_base: An instance with a .query(query_str, top_k) method
                returning a list of dicts (RAG evidence). If None, the RAG step is
                skipped gracefully (evidence = []).
        """
        self._knowledge_base = knowledge_base
        self._app = self._compile_graph()

    def _compile_graph(self) -> object:
        """Build and compile the LangGraph state graph."""
        workflow = StateGraph(SupervisorState)

        # Add nodes
        workflow.add_node("ingest_telemetry", self._ingest_telemetry)
        workflow.add_node("evaluate_anomaly", self._evaluate_anomaly)
        workflow.add_node("query_knowledge_base", self._query_knowledge_base)
        workflow.add_node("decide_recovery", self._decide_recovery)
        workflow.add_node("nominal", self._nominal)
        workflow.add_node("unknown", self._unknown)

        # Set entry point
        workflow.set_entry_point("ingest_telemetry")

        # Add edges
        workflow.add_edge("ingest_telemetry", "evaluate_anomaly")
        workflow.add_conditional_edges(
            "evaluate_anomaly",
            self._route_by_anomaly,
            {
                "LIFT_FAULT": "query_knowledge_base",
                "NONE": "nominal",
                "UNKNOWN_FAULT": "unknown",
            },
        )
        workflow.add_edge("query_knowledge_base", "decide_recovery")
        workflow.add_edge("decide_recovery", END)
        workflow.add_edge("nominal", END)
        workflow.add_edge("unknown", END)

        return workflow.compile()

    def _ingest_telemetry(self, state: SupervisorState) -> dict:
        """Pass-through node: telemetry is already in state."""
        return {}  # No state mutation

    def _evaluate_anomaly(self, state: SupervisorState) -> dict:
        """Deterministic anomaly detection based on telemetry."""
        telemetry = state["telemetry"]
        if not telemetry:
            return {
                "anomaly": Anomaly(
                    type="UNKNOWN_FAULT",
                    vehicle_id=None,
                    reason="No vehicle telemetry supplied; safety state cannot be established.",
                )
            }

        # Sort by vehicle_id (ascending: front to rear)
        sorted_telemetry = sorted(telemetry, key=lambda v: v.vehicle_id)

        for v in sorted_telemetry:
            # Condition 1: explicitly lifted
            if v.is_lifted:
                return {
                    "anomaly": Anomaly(
                        type="LIFT_FAULT",
                        vehicle_id=v.vehicle_id,
                        reason=f"Vehicle {v.vehicle_id} is lifted (is_lifted=True).",
                    )
                }
            # Condition 2: wheel slip with negligible body motion
            if v.wheel_slip >= WHEEL_SLIP_THRESHOLD:
                body_motion = abs(v.x - v.prev_x)
                if body_motion <= MAX_BODY_MOTION_WHILE_SLIPPING:
                    return {
                        "anomaly": Anomaly(
                            type="LIFT_FAULT",
                            vehicle_id=v.vehicle_id,
                            reason=(
                                f"Vehicle {v.vehicle_id}: wheel_slip={v.wheel_slip:.3f} >= "
                                f"{WHEEL_SLIP_THRESHOLD} and body motion={body_motion:.6f} m <= "
                                f"{MAX_BODY_MOTION_WHILE_SLIPPING} m (slipping without translation)."
                            ),
                        )
                    }

        # No anomalies detected
        return {
            "anomaly": Anomaly(
                type="NONE",
                vehicle_id=None,
                reason="All telemetry nominal: no lift faults detected.",
            )
        }

    def _query_knowledge_base(self, state: SupervisorState) -> dict:
        """Query the knowledge base for lift-fault recovery protocol (LIFT_FAULT only)."""
        if state["anomaly"].type != "LIFT_FAULT":
            # Defensive: should not happen due to conditional edges
            return {"evidence": []}
        if self._knowledge_base is None:
            return {"evidence": []}
        try:
            evidence = self._knowledge_base.query(
                "vehicle wheels spinning but not moving lifted off ground fault recovery protocol; "
                "platoon follower switch from CACC to ACC",
                top_k=3,
            )
            return {"evidence": evidence}
        except Exception:  # pragma: no cover - defensive
            # If query fails, continue with empty evidence (safety decision unchanged)
            return {"evidence": []}

    def _decide_recovery(self, state: SupervisorState) -> dict:
        """Deterministic recovery policy for LIFT_FAULT."""
        anomaly = state["anomaly"]
        evidence = state["evidence"]
        telemetry = state["telemetry"]

        if anomaly.type != "LIFT_FAULT":
            # Defensive: should not happen due to conditional edges
            return {
                "decision": RecoveryDecision(
                    status="RECOVERY",
                    anomaly=anomaly,
                    actions=[],
                    evidence=[],
                    rationale="Internal error: decide_recovery called for non-LIFT_FAULT anomaly.",
                )
            }

        vehicle_id = anomaly.vehicle_id
        actions: List[RecoveryAction] = []

        # Action 1: faulted vehicle -> EMERGENCY_STOP
        actions.append(
            RecoveryAction(
                vehicle_id=vehicle_id,
                command="EMERGENCY_STOP",
                detail="Lift fault detected: emergency stop to prevent uncontrolled motion.",
            )
        )

        # Action 2: immediate follower (if present) -> SWITCH_CACC_TO_ACC
        follower_id = vehicle_id + 1
        follower_present = any(v.vehicle_id == follower_id for v in telemetry)
        if follower_present:
            actions.append(
                RecoveryAction(
                    vehicle_id=follower_id,
                    command="SWITCH_CACC_TO_ACC",
                    detail=(
                        f"Follower vehicle {follower_id} switches to ACC due to compromised "
                        f"V2V feedforward from vehicle {vehicle_id}."
                    ),
                )
            )

        # Build rationale
        rationale = (
            f"Lift fault confirmed on vehicle {vehicle_id}. "
            f"Emergency stop issued to vehicle {vehicle_id}."
        )
        if follower_present:
            rationale += f" Follower vehicle {follower_id} switched to ACC."
        else:
            rationale += " No follower vehicle present in telemetry."

        # Evidence is passed through unchanged (RAG provenance preserved)
        return {
            "decision": RecoveryDecision(
                status="RECOVERY",
                anomaly=anomaly,
                actions=actions,
                evidence=evidence,
                rationale=rationale,
            )
        }

    def _nominal(self, state: SupervisorState) -> dict:
        """Nominal case: no anomaly detected."""
        anomaly = state["anomaly"]
        return {
            "decision": RecoveryDecision(
                status="NOMINAL",
                anomaly=anomaly,
                actions=[],
                evidence=[],
                rationale="All vehicles nominal: no recovery actions required.",
            )
        }

    def _unknown(self, state: SupervisorState) -> dict:
        """Unknown fault: no deterministic recovery policy defined."""
        anomaly = state["anomaly"]
        return {
            "decision": RecoveryDecision(
                status="RECOVERY",
                anomaly=anomaly,
                actions=[],
                evidence=[],
                rationale="Unsupported anomaly type; no deterministic recovery policy is defined in M4.",
            )
        }

    def _route_by_anomaly(self, state: SupervisorState) -> str:
        """Route to next node based on anomaly type."""
        return state["anomaly"].type

    def run(self, telemetry: List[VehicleTelemetry]) -> RecoveryDecision:
        """Execute the supervisor graph on the given telemetry.

        Args:
            telemetry: List of VehicleTelemetry instances (may be empty).

        Returns:
            RecoveryDecision containing the anomaly, actions, evidence, and rationale.
        """
        initial_state: SupervisorState = {
            "telemetry": telemetry,
            "anomaly": Anomaly(type="NONE", vehicle_id=None, reason=""),  # placeholder
            "evidence": [],
            "decision": RecoveryDecision(
                status="NOMINAL",  # placeholder
                anomaly=Anomaly(type="NONE", vehicle_id=None, reason=""),
                actions=[],
                evidence=[],
                rationale="",
            ),
        }
        final_state = self._app.invoke(initial_state)
        return final_state["decision"]


# ----------------------------------------------------------------------
# Self-test (runs only when executed directly)
# ----------------------------------------------------------------------
if __name__ == "__main__":  # pragma: no cover
    print("=== M4 PlatoonSupervisor Self-Test ===")
    supervisor = PlatoonSupervisor(knowledge_base=None)

    def make_telemetry(vid, role, x, velocity, accel, slip, lifted, prev_x):
        return VehicleTelemetry(
            vehicle_id=vid,
            role=role,
            x=x,
            velocity=velocity,
            acceleration=accel,
            wheel_slip=slip,
            is_lifted=lifted,
            prev_x=prev_x,
        )

    # Case A: Nominal (3 vehicles normal)
    print("\nCase A: Nominal telemetry (3 vehicles)")
    tel_a = [
        make_telemetry(1, "leader", 0.0, 5.0, 0.0, 0.0, False, -0.1),
        make_telemetry(2, "follower", 5.0, 5.0, 0.0, 0.0, False, 4.9),
        make_telemetry(3, "follower", 10.0, 5.0, 0.0, 0.0, False, 9.9),
    ]
    dec_a = supervisor.run(tel_a)
    print(f"Status: {dec_a.status}")
    print(f"Anomaly: {dec_a.anomaly.type} (vehicle {dec_a.anomaly.vehicle_id})")
    print(f"Actions: {[a.command for a in dec_a.actions]}")
    print(f"Evidence count: {len(dec_a.evidence)}")
    assert dec_a.status == "NOMINAL"
    assert dec_a.anomaly.type == "NONE"
    assert len(dec_a.actions) == 0
    print("PASS")

    # Case B: Lift fault on vehicle 2 (is_lifted=True)
    print("\nCase B: Lift fault on vehicle 2 (is_lifted=True)")
    tel_b = [
        make_telemetry(1, "leader", 0.0, 5.0, 0.0, 0.0, False, -0.1),
        make_telemetry(2, "follower", 5.0, 5.0, 0.0, 0.0, True, 4.9),  # lifted
        make_telemetry(3, "follower", 10.0, 5.0, 0.0, 0.0, False, 9.9),
    ]
    dec_b = supervisor.run(tel_b)
    print(f"Status: {dec_b.status}")
    print(f"Anomaly: {dec_b.anomaly.type} (vehicle {dec_b.anomaly.vehicle_id})")
    print(f"Reason: {dec_b.anomaly.reason}")
    print(f"Actions: {[(a.vehicle_id, a.command) for a in dec_b.actions]}")
    print(f"Evidence count: {len(dec_b.evidence)}")
    assert dec_b.status == "RECOVERY"
    assert dec_b.anomaly.type == "LIFT_FAULT"
    assert dec_b.anomaly.vehicle_id == 2
    assert len(dec_b.actions) == 2
    action_commands = {a.vehicle_id: a.command for a in dec_b.actions}
    assert action_commands.get(2) == "EMERGENCY_STOP"
    assert action_commands.get(3) == "SWITCH_CACC_TO_ACC"
    print("PASS")

    # Case C: Ordering robustness (same as B but shuffled)
    print("\nCase C: Ordering robustness (shuffled telemetry)")
    tel_c = [
        tel_b[2],  # vehicle 3
        tel_b[0],  # vehicle 1
        tel_b[1],  # vehicle 2 (lifted)
    ]
    dec_c = supervisor.run(tel_c)
    print(f"Status: {dec_c.status}")
    print(f"Anomaly: {dec_c.anomaly.type} (vehicle {dec_c.anomaly.vehicle_id})")
    print(f"Actions: {[(a.vehicle_id, a.command) for a in dec_c.actions]}")
    assert dec_c == dec_b, "Decisions should be value-equal despite telemetry order"
    print("PASS (value-equality confirmed)")

    # Case D: Empty telemetry
    print("\nCase D: Empty telemetry")
    tel_d: List[VehicleTelemetry] = []
    dec_d = supervisor.run(tel_d)
    print(f"Status: {dec_d.status}")
    print(f"Anomaly: {dec_d.anomaly.type} (vehicle {dec_d.anomaly.vehicle_id})")
    print(f"Reason: {dec_d.anomaly.reason}")
    print(f"Actions: {len(dec_d.actions)}")
    print(f"Evidence count: {len(dec_d.evidence)}")
    assert dec_d.status == "RECOVERY"
    assert dec_d.anomaly.type == "UNKNOWN_FAULT"
    assert dec_d.anomaly.vehicle_id is None
    assert len(dec_d.actions) == 0
    assert len(dec_d.evidence) == 0
    print("PASS")

    print("\nNote: With a real KnowledgeBase injected, the LIFT_FAULT run would attach")
    print("documented protocol citations (source_filename, page, score) as evidence.")
    print("\nAll self-tests passed!")