"""Orchestration loop (v0.1) — the harness control cycle for ONE incident.

    build context -> assess mode -> retrieve knowledge -> reason (advisory)
                  -> validate -> adjudicate (deterministic authority) -> audit

This is ordinary Python; only the `reason` step consults a model. On the user's machine
the same graph is expressed with LangGraph (M4); here it is linear so it runs anywhere.
"""
from __future__ import annotations

import time
from typing import Any, Dict, List, Optional, Sequence

from .audit import AuditLogger
from .config import HarnessConfig, DEFAULT_CONFIG
from .knowledge import KnowledgeRetriever
from .reasoner import make_reasoner
from .safety_interface import SafetyInterface
from .schemas import (AuditRecord, CommMetrics, IncidentContext,
                      RecoveryRecommendation, VehicleState)
from .telemetry import build_incident_context, min_center_gap
from .tools import ToolRegistry
from .validator import validate


class HarnessRuntime:
    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG, run_id: str = "run",
                 knowledge_base: Any = None):
        self._cfg = config
        self._run_id = run_id
        self._knowledge = KnowledgeRetriever(config, knowledge_base)
        self._reasoner = make_reasoner(config)
        self._safety = SafetyInterface(config, knowledge_base)
        self._audit = AuditLogger(config, run_id)
        self._crew = None
        if config.enable_crew_explainer:
            from .crew_explainer import CrewExplainer
            self._crew = CrewExplainer(config, knowledge_base)

    @property
    def audit(self) -> AuditLogger:
        return self._audit

    @property
    def authority_name(self) -> str:
        return self._safety.authority_name

    def handle_incident(
        self,
        *,
        t: float,
        states: Sequence[VehicleState],
        comm: CommMetrics,
        spacing_error_m: float,
        active_controller: str = "cacc",
        recent_faults: Optional[List[str]] = None,
        outcome_delta: Optional[Dict[str, Any]] = None,
    ) -> AuditRecord:
        t0 = time.perf_counter()

        # 1. context
        ctx = build_incident_context(
            t=t, states=states, comm=comm, spacing_error_m=spacing_error_m,
            active_controller=active_controller, recent_faults=recent_faults, config=self._cfg)

        # 2. retrieve knowledge
        playbook = self._knowledge.retrieve_playbook(ctx.mode, ctx=ctx)
        history = self._knowledge.read_fault_history()

        # 3. advisory reasoning (the only model call)
        tools = ToolRegistry(states, comm, ctx, self._knowledge, self._cfg)
        proposal: RecoveryRecommendation = self._reasoner.recommend(ctx, playbook, history)
        tools.propose_recovery_action(proposal)

        # 4. validate (deterministic gates)
        vres = validate(proposal, ctx, self._cfg)

        # 5. adjudicate — deterministic authority decides & applies
        applied_command = None
        verdict_dict: Dict[str, Any] = {"adjudicated": False}
        if vres.ok and vres.normalized is not None:
            verdict = self._safety.adjudicate(states, vres.normalized)
            applied_command = verdict.applied_command
            verdict_dict = {"adjudicated": True, "approved": verdict.approved,
                            "authority": verdict.authority, "status": verdict.status,
                            "detail": verdict.detail}

        # 6. (optional) CrewAI diagnosis/explanation stage — advisory, post-adjudication
        explanation: Dict[str, Any] = {}
        if self._crew is not None:
            explanation = self._crew.explain(
                proposal=proposal, applied_command=applied_command,
                status=verdict_dict.get("status", "NOMINAL"), states=states)

        # 7. audit
        rec = AuditRecord(
            run_id=self._run_id, t=t,
            sim_state={"min_gap_m": round(min_center_gap(states), 3),
                       "spacing_error_m": round(spacing_error_m, 3),
                       "n_vehicles": len(states)},
            context_given=ctx.to_prompt_dict(),
            model_proposal=proposal.to_dict(),
            validator_result={"ok": vres.ok, "reasons": vres.reasons},
            supervisor_verdict=verdict_dict,
            action_applied=applied_command,
            outcome_delta=outcome_delta or {},
            latency_ms=round((time.perf_counter() - t0) * 1000.0, 2),
            tokens=0,
            explanation=explanation,
        )
        self._audit.log(rec)

        # controlled memory write (after the decision, never by the model mid-loop)
        self._knowledge.append_incident(
            {"t": t, "mode": ctx.mode, "fault": proposal.fault_category,
             "action": applied_command or proposal.recommended_action})
        return rec
