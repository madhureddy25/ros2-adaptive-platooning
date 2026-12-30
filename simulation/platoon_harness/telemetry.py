"""Read-only telemetry adapters.

Turns raw simulation state (or a CSV row, or the project's VehicleTelemetry objects)
into the harness's typed VehicleState list and a compact IncidentContext.
NOTHING here writes to the simulation.
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence

from .config import HarnessConfig, DEFAULT_CONFIG
from .schemas import CommMetrics, IncidentContext, VehicleState


def states_from_rows(rows: Sequence[Dict[str, Any]]) -> List[VehicleState]:
    """Build VehicleState list from dict rows (e.g. a telemetry CSV frame)."""
    out: List[VehicleState] = []
    for r in rows:
        out.append(VehicleState(
            vehicle_id=int(r.get("vehicle_id", r.get("vid", 0))),
            role=str(r.get("role", "follower")),
            x=float(r.get("x", 0.0)),
            velocity=float(r.get("velocity", r.get("v", 0.0))),
            acceleration=float(r.get("acceleration", r.get("a", 0.0))),
            prev_x=float(r.get("prev_x", 0.0)),
            wheel_slip=float(r.get("wheel_slip", 0.0)),
            is_lifted=bool(r.get("is_lifted", False)),
        ))
    return out


def min_center_gap(states: Sequence[VehicleState]) -> float:
    """Minimum center-to-center spacing between consecutive vehicles (by x)."""
    xs = sorted((s.x for s in states))
    if len(xs) < 2:
        return float("inf")
    return min(xs[i + 1] - xs[i] for i in range(len(xs) - 1))


def build_incident_context(
    *,
    t: float,
    states: Sequence[VehicleState],
    comm: CommMetrics,
    spacing_error_m: float,
    active_controller: str,
    recent_faults: Optional[List[str]] = None,
    config: HarnessConfig = DEFAULT_CONFIG,
    signals: Optional[Dict[str, float]] = None,
    extended: bool = False,
) -> IncidentContext:
    """Assemble the compact, bounded descriptor handed to the reasoner. signals / extended (item 5): measured
    signals of the recovery playbook and the extended fault vocabulary; both off by default."""
    return IncidentContext(
        t=t,
        mode=config.mode_from_aoi(comm.aoi_s),
        comm=comm,
        spacing_error_m=spacing_error_m,
        min_gap_m=min_center_gap(states),
        active_controller=active_controller,
        recent_faults=list(recent_faults or []),
        signals=dict(signals) if signals else None,
        extended=bool(extended),
    )


def to_supervisor_telemetry(states: Sequence[VehicleState]) -> List[Any]:
    """Convert to the project's src.agents.supervisor.VehicleTelemetry objects.

    Imported lazily so this module works even when langgraph (a supervisor dep)
    is not installed in the current environment.
    """
    try:
        from src.agents.supervisor import VehicleTelemetry  # type: ignore
    except Exception:
        # Fallback: a lightweight stand-in with the same fields.
        from dataclasses import make_dataclass
        VehicleTelemetry = make_dataclass(  # type: ignore
            "VehicleTelemetry",
            ["vehicle_id", "role", "x", "velocity", "acceleration",
             "wheel_slip", "is_lifted", "prev_x"],
        )
    return [
        VehicleTelemetry(
            vehicle_id=s.vehicle_id, role=s.role, x=s.x, velocity=s.velocity,
            acceleration=s.acceleration, wheel_slip=s.wheel_slip,
            is_lifted=s.is_lifted, prev_x=s.prev_x,
        )
        for s in states
    ]
