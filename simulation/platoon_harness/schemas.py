"""Typed data contracts for the harness (NOOA principle: typed I/O, not free text).

Everything crossing the model boundary is a typed object, so malformed or out-of-vocab
output is rejected before it can reach the deterministic authority.
"""
from __future__ import annotations

from dataclasses import dataclass, field, asdict
from typing import Any, Dict, List, Optional

# ----------------------------------------------------------------------
# Allowed recovery actions — the model's ENTIRE action vocabulary.
# Each maps to something the deterministic supervisor/arbiter can enforce.
# ----------------------------------------------------------------------
ALLOWED_ACTIONS = (
    "MAINTAIN",                 # keep current controller/headway
    "INCREASE_HEADWAY",         # widen time-gap (within [headway_min, headway_max])
    "SWITCH_CACC_TO_ACC",       # fall back to ACC (supervisor command)
    "EMERGENCY_STOP",           # supervisor command
    "REQUEST_LEADER_ELECTION",  # hand to M5 topology/election (advisory trigger)
)

FAULT_CATEGORIES = (
    "NONE",
    "PREDECESSOR_BLACKOUT",
    "DEGRADED_LINK",
    "CASCADE_LOSS",
    "LIFT_FAULT",
    "LEADER_LOSS",
    "EMV_PREEMPTION",
    "UNKNOWN",
)
# Extended vocabulary (item 5, recovery playbook): only accepted for contexts built with extended=True, so the
# original Track-B path (prompt, validation, enum mapping) is unchanged.
EXTENDED_FAULT_CATEGORIES = FAULT_CATEGORIES + (
    "V2V_DATA_FAULT",            # fresh V2V data contradict the range sensor (GPS jump / spoofed position, speed)
    "PREDECESSOR_NOT_TRACKING",  # the car ahead does not achieve what it commands (failed drive)
    "STRING_AMPLIFICATION",      # runtime monitor: a disturbance grows from car to car
    "SENSOR_FAULT",              # the range sensor has no valid target
)


@dataclass(frozen=True)
class VehicleState:
    vehicle_id: int
    role: str          # "leader" | "follower"
    x: float
    velocity: float
    acceleration: float
    prev_x: float = 0.0
    wheel_slip: float = 0.0
    is_lifted: bool = False


@dataclass(frozen=True)
class CommMetrics:
    delay_ms: float
    loss: float          # packet-loss fraction 0..1
    aoi_s: float         # age of information (predecessor)
    jitter_ms: float = 0.0
    publish_rate_hz: float = 0.0


@dataclass(frozen=True)
class IncidentContext:
    """Compact, bounded descriptor handed to the reasoner (NOT the full arrays)."""
    t: float
    mode: str                      # NORMAL | DEGRADED | BLACKOUT
    comm: CommMetrics
    spacing_error_m: float
    min_gap_m: float
    active_controller: str
    recent_faults: List[str] = field(default_factory=list)
    signals: Optional[Dict[str, float]] = None   # item 5: extended measured signals (see recovery_playbook.json)
    extended: bool = False                        # item 5: extended fault vocabulary + prompt

    def to_prompt_dict(self) -> Dict[str, Any]:
        d = self._core_prompt_dict()
        if self.signals:
            d["signals"] = {k: round(float(v), 3) for k, v in self.signals.items() if v is not None}
        return d

    def _core_prompt_dict(self) -> Dict[str, Any]:
        return {
            "t": round(self.t, 2),
            "mode": self.mode,
            "comm": {"delay_ms": round(self.comm.delay_ms, 1),
                     "loss": round(self.comm.loss, 3),
                     "aoi_s": round(self.comm.aoi_s, 3)},
            "spacing_error_m": round(self.spacing_error_m, 3),
            "min_gap_m": round(self.min_gap_m, 3),
            "active_controller": self.active_controller,
            "recent_faults": list(self.recent_faults),
        }


@dataclass
class RecoveryRecommendation:
    """What the advisory reasoner proposes. Validated before it can act."""
    fault_category: str
    recommended_action: str
    params: Dict[str, Any] = field(default_factory=dict)
    rationale: str = ""
    evidence: List[str] = field(default_factory=list)
    source: str = "stub"           # "stub" | "litellm" | "rules"

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class ValidationResult:
    ok: bool
    reasons: List[str] = field(default_factory=list)   # why rejected (empty if ok)
    normalized: Optional[RecoveryRecommendation] = None  # clamped/cleaned copy


@dataclass
class AuditRecord:
    """One record per decision — the reproducibility trail."""
    run_id: str
    t: float
    sim_state: Dict[str, Any]
    context_given: Dict[str, Any]
    model_proposal: Optional[Dict[str, Any]]
    validator_result: Dict[str, Any]
    supervisor_verdict: Dict[str, Any]
    action_applied: Optional[str]
    outcome_delta: Dict[str, Any] = field(default_factory=dict)
    latency_ms: float = 0.0
    tokens: int = 0
    explanation: Dict[str, Any] = field(default_factory=dict)  # CrewAI diagnosis (v0.3)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)
