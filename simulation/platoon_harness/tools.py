"""Tool registry — the model's ENTIRE world. Few tools beat many.

All tools are read-only except propose_recovery_action, which merely submits a typed
proposal to the validator. No tool can command a vehicle or mutate the simulation.
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence

from .config import HarnessConfig, DEFAULT_CONFIG
from .knowledge import KnowledgeRetriever
from .schemas import CommMetrics, IncidentContext, RecoveryRecommendation, VehicleState


class ToolRegistry:
    def __init__(
        self,
        states: Sequence[VehicleState],
        comm: CommMetrics,
        context: IncidentContext,
        knowledge: KnowledgeRetriever,
        config: HarnessConfig = DEFAULT_CONFIG,
    ):
        self._states = list(states)
        self._comm = comm
        self._ctx = context
        self._kn = knowledge
        self._cfg = config
        self._proposal: Optional[RecoveryRecommendation] = None

    # --- read-only tools ---
    def read_vehicle_states(self) -> List[Dict[str, Any]]:
        # bounded preview; full objects stay live in Python (pass-by-reference spirit)
        return [{"id": s.vehicle_id, "role": s.role, "v": round(s.velocity, 2),
                 "a": round(s.acceleration, 2)} for s in self._states]

    def read_comm_metrics(self) -> Dict[str, Any]:
        return {"delay_ms": self._comm.delay_ms, "loss": self._comm.loss,
                "aoi_s": self._comm.aoi_s, "mode": self._ctx.mode}

    def read_fault_history(self, k: int = 5) -> List[Dict[str, Any]]:
        return self._kn.read_fault_history(k)

    def retrieve_playbook(self, mode: Optional[str] = None) -> List[Dict[str, Any]]:
        return self._kn.retrieve_playbook(mode or self._ctx.mode)

    # --- the single "write" (proposal only) ---
    def propose_recovery_action(self, rec: RecoveryRecommendation) -> None:
        self._proposal = rec

    @property
    def proposal(self) -> Optional[RecoveryRecommendation]:
        return self._proposal

    def as_callable_map(self) -> Dict[str, Any]:
        """Expose tools for an LLM tool-calling backend."""
        return {
            "read_vehicle_states": self.read_vehicle_states,
            "read_comm_metrics": self.read_comm_metrics,
            "read_fault_history": self.read_fault_history,
            "retrieve_playbook": self.retrieve_playbook,
            "propose_recovery_action": self.propose_recovery_action,
        }
