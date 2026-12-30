"""Governance layer — hand the VALIDATED proposal to the deterministic authority.

The project's PlatoonSupervisor (M4) and SafetyArbiter (4.6 m floor) retain final
authority. This module calls them and returns their verdict. If those modules can't be
imported (e.g. langgraph not installed in the current env), a DeterministicFallback with
the SAME contract is used so the invariant still holds and the harness still runs.

Invariants guaranteed here:
    executed == safety-approved
    applied  == deterministic(proposed)
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, List, Optional, Sequence

from .config import HarnessConfig, DEFAULT_CONFIG
from .schemas import RecoveryRecommendation, VehicleState
from .telemetry import min_center_gap, to_supervisor_telemetry


@dataclass
class SupervisorVerdict:
    approved: bool
    applied_command: Optional[str]     # what deterministic authority actually applies
    authority: str                     # "PlatoonSupervisor" | "DeterministicFallback"
    status: str                        # "NOMINAL" | "RECOVERY"
    detail: str = ""


class _DeterministicFallback:
    """Mirrors the supervisor contract for offline runs. Conservative by design."""
    authority = "DeterministicFallback"

    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG):
        self._cfg = config

    def decide(self, states: Sequence[VehicleState],
               proposal: RecoveryRecommendation) -> SupervisorVerdict:
        c = self._cfg
        # Hard safety first: lift fault or sub-floor gap -> emergency stop regardless of proposal.
        if any(s.is_lifted for s in states):
            return SupervisorVerdict(True, "EMERGENCY_STOP", self.authority, "RECOVERY",
                                     "Lift fault detected (deterministic override).")
        if min_center_gap(states) <= c.vehicle_length_m:
            return SupervisorVerdict(True, "EMERGENCY_STOP", self.authority, "RECOVERY",
                                     "Gap at/below vehicle-length floor.")
        # Otherwise approve only safe advisory actions; map to applied command.
        action = proposal.recommended_action
        if action in ("SWITCH_CACC_TO_ACC", "EMERGENCY_STOP"):
            return SupervisorVerdict(True, action, self.authority, "RECOVERY",
                                     "Approved deterministic recovery command.")
        if action in ("INCREASE_HEADWAY", "MAINTAIN", "REQUEST_LEADER_ELECTION"):
            # advisory-only actions: approved but no emergency command applied
            return SupervisorVerdict(True, None, self.authority, "NOMINAL",
                                     f"Advisory '{action}' accepted; no override applied.")
        return SupervisorVerdict(False, None, self.authority, "NOMINAL",
                                 f"Unrecognized action '{action}' rejected.")


class SafetyInterface:
    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG, knowledge_base: Any = None):
        self._cfg = config
        self._kb = knowledge_base
        self._supervisor = None
        self._fallback = _DeterministicFallback(config)
        self._using_real = False
        self._init_authority()

    def _init_authority(self) -> None:
        try:
            from src.agents.supervisor import PlatoonSupervisor  # type: ignore
            self._supervisor = PlatoonSupervisor(knowledge_base=self._kb)
            self._using_real = True
        except Exception:
            self._supervisor = None
            self._using_real = False

    @property
    def authority_name(self) -> str:
        return "PlatoonSupervisor" if self._using_real else "DeterministicFallback"

    def _hard_safety_gate(self, states: Sequence[VehicleState]) -> Optional[SupervisorVerdict]:
        """Deterministic invariant enforced on EVERY path, independent of the model and
        of the supervisor's anomaly taxonomy: a lift fault or a center-to-center gap at/
        below the vehicle-length floor forces an EMERGENCY_STOP. This is the collision
        threshold guarantee (SafetyArbiter's 4.6 m floor) expressed as a hard gate."""
        if any(s.is_lifted for s in states):
            return SupervisorVerdict(True, "EMERGENCY_STOP", "HardSafetyGate", "RECOVERY",
                                     "Lift fault (deterministic hard gate).")
        if min_center_gap(states) <= self._cfg.vehicle_length_m:
            return SupervisorVerdict(True, "EMERGENCY_STOP", "HardSafetyGate", "RECOVERY",
                                     "Center-to-center gap at/below vehicle-length floor.")
        return None

    def adjudicate(self, states: Sequence[VehicleState],
                   proposal: RecoveryRecommendation) -> SupervisorVerdict:
        """Final authority. The proposal is advisory input only."""
        gate = self._hard_safety_gate(states)
        if gate is not None:
            return gate
        if not self._using_real:
            return self._fallback.decide(states, proposal)
        try:
            telem = to_supervisor_telemetry(states)
            decision = self._supervisor.run(telem)  # type: ignore
            applied = decision.actions[0].command if getattr(decision, "actions", None) else None
            # approved == the deterministic supervisor produced a decision; the APPLIED
            # command is always the supervisor's, never the raw model proposal.
            return SupervisorVerdict(
                approved=True,
                applied_command=applied,
                authority="PlatoonSupervisor",
                status=getattr(decision, "status", "NOMINAL"),
                detail=getattr(decision, "rationale", ""),
            )
        except Exception as e:  # never let the authority crash a run
            v = self._fallback.decide(states, proposal)
            v.detail = f"supervisor error, fell back: {e!r}; {v.detail}"
            return v
