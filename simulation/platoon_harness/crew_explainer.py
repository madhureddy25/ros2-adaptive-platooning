"""v0.3 — CrewAI diagnosis/explanation stage (the 'evaluator' half of the split).

Your src/agents/crew.py DiagnosticCrew is advisory-only: it EXPLAINS a deterministic
decision and grounds it in M3 RAG; it never proposes or changes actions. So the harness
uses it AFTER adjudication to attach a human-readable diagnosis + citations to the audit
record. This respects the crew's hard invariant (M4 decides, M5.3b explains).

Enabled with HARNESS_CREW=on (default off, to keep runs fast). Degrades gracefully: if
crewai/the crew import fails, or no key is set, it returns the crew's deterministic
fallback narrative and never breaks a run.
"""
from __future__ import annotations

import contextlib
import io
import os
from typing import Any, Dict, List, Optional, Sequence

from .config import HarnessConfig, DEFAULT_CONFIG
from .schemas import RecoveryRecommendation, VehicleState


# ---- minimal decision shim matching what DiagnosticCrew.run() duck-types ----
class _Anom:
    def __init__(self, type_, vehicle_id=None, reason=""):
        self.type = type_; self.vehicle_id = vehicle_id; self.reason = reason


class _Act:
    def __init__(self, vehicle_id, command, detail=""):
        self.vehicle_id = vehicle_id; self.command = command; self.detail = detail


class _Dec:
    def __init__(self, status, anomaly, actions, evidence=None, rationale=""):
        self.status = status; self.anomaly = anomaly; self.actions = actions
        self.evidence = evidence or []; self.rationale = rationale


_FAULT_TO_ANOMALY = {
    "LIFT_FAULT": "LIFT_FAULT", "LEADER_LOSS": "LEADER_DROPOUT",
    "PREDECESSOR_BLACKOUT": "UNKNOWN_FAULT", "DEGRADED_LINK": "UNKNOWN_FAULT",
    "CASCADE_LOSS": "UNKNOWN_FAULT", "EMV_PREEMPTION": "UNKNOWN_FAULT",
    "NONE": "NONE", "UNKNOWN": "UNKNOWN_FAULT",
}


@contextlib.contextmanager
def _silence():
    """Fully suppress CrewAI's rich-console output, including panels bound to the original
    terminal file descriptors (which a plain redirect_stdout cannot catch). Heavily guarded
    so it never breaks a run; restores the real streams afterward."""
    import sys
    sink = io.StringIO()
    old_out_fd = old_err_fd = devnull = None
    try:
        sys.stdout.flush(); sys.stderr.flush()
        devnull = os.open(os.devnull, os.O_WRONLY)
        old_out_fd, old_err_fd = os.dup(1), os.dup(2)
        os.dup2(devnull, 1); os.dup2(devnull, 2)
    except Exception:
        pass
    try:
        with contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink):
            yield
    finally:
        try:
            sys.stdout.flush(); sys.stderr.flush()
        except Exception:
            pass
        try:
            if old_out_fd is not None:
                os.dup2(old_out_fd, 1); os.close(old_out_fd)
            if old_err_fd is not None:
                os.dup2(old_err_fd, 2); os.close(old_err_fd)
            if devnull is not None:
                os.close(devnull)
        except Exception:
            pass


def _target_vehicle(states: Sequence[VehicleState]) -> int:
    for s in states:
        if s.is_lifted:
            return s.vehicle_id
    followers = [s for s in states if s.role != "leader"]
    return followers[-1].vehicle_id if followers else (states[0].vehicle_id if states else 2)


class CrewExplainer:
    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG, knowledge_base: Any = None):
        self._cfg = config
        self._kb = knowledge_base
        self._crew = None
        self._ready = False
        self._init_crew()

    def _init_crew(self) -> None:
        try:
            from src.agents.crew import DiagnosticCrew  # type: ignore
            self._crew = DiagnosticCrew(knowledge_base=self._kb)
            self._ready = True
        except Exception:
            self._crew = None
            self._ready = False

    @property
    def available(self) -> bool:
        return self._ready

    def explain(self, proposal: RecoveryRecommendation, applied_command: Optional[str],
                status: str, states: Sequence[VehicleState]) -> Dict[str, Any]:
        """Return a diagnosis dict for the audit record. Never raises."""
        if not self._ready:
            return {"available": False}
        vid = _target_vehicle(states)
        # Derive the anomaly the crew explains from what ACTUALLY happened (the applied
        # deterministic action), not the advisory proposal, so the narrative is faithful.
        if applied_command == "EMERGENCY_STOP" and any(s.is_lifted for s in states):
            anomaly_type = "LIFT_FAULT"
        elif applied_command in ("EMERGENCY_STOP", "SWITCH_CACC_TO_ACC"):
            anomaly_type = _FAULT_TO_ANOMALY.get(proposal.fault_category, "UNKNOWN_FAULT")
            if anomaly_type == "NONE":
                anomaly_type = "UNKNOWN_FAULT"
        else:
            anomaly_type = _FAULT_TO_ANOMALY.get(proposal.fault_category, "UNKNOWN_FAULT")
        anomaly = _Anom(anomaly_type, vehicle_id=vid, reason=proposal.rationale)
        actions: List[_Act] = []
        if applied_command:
            actions.append(_Act(vid, applied_command, "deterministic authority"))
        decision = _Dec(status=status or "NOMINAL", anomaly=anomaly, actions=actions,
                        rationale=proposal.rationale)
        try:
            # Suppress CrewAI's verbose rich-console banners so the harness output
            # (and any replay log) stays clean. The narrative is returned in the object,
            # not printed, so nothing useful is lost.
            with _silence():
                adv = self._crew.run(decision=decision)  # type: ignore
            return {
                "available": True,
                "generated_by": getattr(adv, "generated_by", "unknown"),
                "diagnosis": (getattr(adv, "diagnosis", "") or "")[:600],
                "proposed_plan": list(getattr(adv, "proposed_plan", [])),
                "citations": len(getattr(adv, "citations", []) or []),
            }
        except Exception as e:
            return {"available": True, "error": repr(e)[:160]}
