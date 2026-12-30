"""platoon_harness — additive AI Agent Harness layer for Phase-1 cooperative platooning.

This package is ADDITIVE. It never edits the frozen `src/` controller code and never
writes a motor command. It reads telemetry, builds a compact incident context, asks an
advisory reasoner for a recovery recommendation, validates it against deterministic
bounds, and routes the validated proposal through the project's deterministic authority
(PlatoonSupervisor / SafetyArbiter), which retains final control.

Invariants enforced by this package:
    executed == safety-approved
    applied  == deterministic(proposed)

The LLM is advisory only. See README.md for the full design and the v0.1->v0.5 plan.
"""

from .schemas import (
    ALLOWED_ACTIONS,
    AuditRecord,
    CommMetrics,
    IncidentContext,
    RecoveryRecommendation,
    ValidationResult,
    VehicleState,
)
from .config import HarnessConfig

__all__ = [
    "ALLOWED_ACTIONS",
    "AuditRecord",
    "CommMetrics",
    "IncidentContext",
    "RecoveryRecommendation",
    "ValidationResult",
    "VehicleState",
    "HarnessConfig",
]

__version__ = "0.1.0"
