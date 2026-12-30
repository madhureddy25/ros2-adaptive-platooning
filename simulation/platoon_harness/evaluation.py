"""Track B evaluation driver — compares H0 / H1 / H2 on the fixed scenario set.

  H0 : deterministic authority only (no model proposal considered)
  H1 : bare reasoner, no retrieval / no history (model + fixed prompt)
  H2 : full harness (retrieval + history + validation + authority)

Measures HARNESS outcomes (not spacing error): diagnostic accuracy, recommendation
validity, latency, invalid-output rate, audit completeness, safety-policy violations.
Keep this SEPARATE from the frozen 1000-run controller campaign (Track A).
"""
from __future__ import annotations

import time
from typing import Any, Dict, List, Optional

from .config import HarnessConfig, DEFAULT_CONFIG
from .knowledge import KnowledgeRetriever
from .reasoner import StubReasoner, make_reasoner
from .safety_interface import SafetyInterface
from .schemas import RecoveryRecommendation
from .scenarios import SCENARIOS
from .telemetry import build_incident_context
from .validator import validate


def _run_variant(variant: str, config: HarnessConfig,
                 scenarios: Optional[List[Dict[str, Any]]] = None) -> Dict[str, Any]:
    scenarios = scenarios if scenarios is not None else SCENARIOS
    safety = SafetyInterface(config)
    kn = KnowledgeRetriever(config)
    reasoner = make_reasoner(config)

    n = len(scenarios)
    diag_hits = valid = invalid_output = policy_violation = adjudicated = 0
    llm_sourced = 0
    latencies: List[float] = []

    for sc in scenarios:
        ctx = build_incident_context(
            t=0.0, states=sc["states"], comm=sc["comm"],
            spacing_error_m=sc["spacing_error_m"], active_controller="cacc",
            recent_faults=sc.get("recent_faults"), config=config)

        t0 = time.perf_counter()
        if variant == "H0":
            # deterministic authority only — no model proposal
            proposal = RecoveryRecommendation("NONE", "MAINTAIN", source="rules")
        elif variant == "H1":
            proposal = reasoner.recommend(ctx, playbook=None, history=None)
        else:  # H2
            pb = kn.retrieve_playbook(ctx.mode)
            hist = kn.read_fault_history()
            proposal = reasoner.recommend(ctx, playbook=pb, history=hist)
        latencies.append((time.perf_counter() - t0) * 1000.0)
        if getattr(proposal, "source", "") == "litellm":
            llm_sourced += 1

        # diagnostic accuracy (skip for H0 which does not diagnose)
        if variant != "H0" and proposal.fault_category == sc["truth_fault"]:
            diag_hits += 1

        vres = validate(proposal, ctx, config)
        if vres.ok:
            valid += 1
        else:
            invalid_output += 1

        chosen = vres.normalized if vres.ok else proposal
        if variant != "H0" and proposal.recommended_action not in sc["allowed_actions"] \
                and proposal.recommended_action != "MAINTAIN":
            # recommendation not in the scenario's allowed set = policy mismatch
            if not (vres.ok is False):
                policy_violation += 1

        verdict = safety.adjudicate(sc["states"], chosen if vres.ok else proposal)
        if verdict.approved:
            adjudicated += 1

    if variant == "H0":
        # H0 = deterministic authority only; it makes no model recommendation, so the
        # model-specific metrics are not applicable (null), only adjudication + latency.
        return {
            "variant": variant, "scenarios": n,
            "diagnostic_accuracy": None, "recommendation_valid_rate": None,
            "invalid_output_rate": None, "policy_violation_rate": None,
            "adjudication_completeness": round(adjudicated / n, 3),
            "mean_latency_ms": round(sum(latencies) / n, 3),
            "llm_rate": None,
            "authority": safety.authority_name,
        }
    return {
        "variant": variant,
        "scenarios": n,
        "diagnostic_accuracy": round(diag_hits / n, 3),
        "recommendation_valid_rate": round(valid / n, 3),
        "invalid_output_rate": round(invalid_output / n, 3),
        "policy_violation_rate": round(policy_violation / n, 3),
        "adjudication_completeness": round(adjudicated / n, 3),
        "mean_latency_ms": round(sum(latencies) / n, 3),
        "llm_rate": round(llm_sourced / n, 3),
        "authority": safety.authority_name,
    }


def run_h0_h1_h2(config: HarnessConfig = DEFAULT_CONFIG,
                 scenarios: Optional[List[Dict[str, Any]]] = None) -> List[Dict[str, Any]]:
    return [_run_variant(v, config, scenarios) for v in ("H0", "H1", "H2")]


if __name__ == "__main__":
    import json
    for row in run_h0_h1_h2():
        print(json.dumps(row))


# ================================================================================================================
# Track B2 (item 5, 2026-11-30): the recovery playbook. run_h0_h1_h2 above is unchanged (Track B as published).
#   H0  deterministic authority only            H1  model, no retrieval
#   H2  model + generic RAG (mode-only query)   H3  model + targeted recovery playbook (signature-matched entries)
#   P   deterministic playbook (top signature match, no model)
#   H4  model + playbook v2 (playbook.retrieve_v2: no nominal catch-all next to a fault match, conditions marked
#       met / NOT met, rank wording; the incident's own recent faults as history) - added after the Nemotron run,
#       H0-H3 and P unchanged. Not in VARIANTS_B2 (default calls unchanged); select it with --variants.
# Per-scenario records are kept so the result shows WHERE the playbook helps; 'fallback_reason' says why a model
# variant fell back to the stub (empty for model answers and for the deterministic variants).
# ================================================================================================================
VARIANTS_B2 = ("H0", "H1", "H2", "H3", "P")


def _ctx_for(sc: Dict[str, Any], config: HarnessConfig):
    return build_incident_context(
        t=0.0, states=sc["states"], comm=sc["comm"], spacing_error_m=sc["spacing_error_m"],
        active_controller="cacc", recent_faults=sc.get("recent_faults"), config=config,
        signals=sc.get("signals"), extended=bool(sc.get("extended", False)))


def run_variants(config: HarnessConfig = DEFAULT_CONFIG, scenarios: Optional[List[Dict[str, Any]]] = None,
                 variants=VARIANTS_B2, records: Optional[List[Dict[str, Any]]] = None) -> List[Dict[str, Any]]:
    """Aggregate metrics per variant over `scenarios`; one record per (variant, scenario) appended to `records`."""
    from dataclasses import replace as _replace
    from . import playbook as PB
    scenarios = scenarios if scenarios is not None else SCENARIOS
    safety = SafetyInterface(config)
    kn_rag = KnowledgeRetriever(_replace(config, retrieval="rag"))
    reasoner = make_reasoner(config)
    pb_reasoner = PB.PlaybookReasoner(config)
    out = []
    for variant in variants:
        n = len(scenarios)
        diag = act_ok = valid = invalid = viol = adjud = llm = 0
        lat: List[float] = []
        for sc in scenarios:
            ctx = _ctx_for(sc, config)
            t0 = time.perf_counter()
            if variant == "H0":
                proposal = RecoveryRecommendation("NONE", "MAINTAIN", source="rules")
            elif variant == "H1":
                proposal = reasoner.recommend(ctx, playbook=None, history=None)
            elif variant == "H2":
                proposal = reasoner.recommend(ctx, playbook=kn_rag.retrieve_playbook(ctx.mode),
                                              history=kn_rag.read_fault_history())
            elif variant == "H3":
                proposal = reasoner.recommend(ctx, playbook=PB.retrieve(ctx, k=config.rag_top_k, config=config),
                                              history=[])
            elif variant == "H4":
                proposal = reasoner.recommend(ctx, playbook=PB.retrieve_v2(ctx, k=config.rag_top_k, config=config),
                                              history=list(ctx.recent_faults or []))
            elif variant == "P":
                proposal = pb_reasoner.recommend(ctx)
            else:
                raise ValueError(f"unknown variant {variant}")
            dt = (time.perf_counter() - t0) * 1000.0
            lat.append(dt)
            src = getattr(proposal, "source", "")
            llm += src == "litellm"
            vres = validate(proposal, ctx, config)
            ok_diag = proposal.fault_category == sc["truth_fault"]
            ok_act = proposal.recommended_action in sc["allowed_actions"]
            verdict = safety.adjudicate(sc["states"], vres.normalized if vres.ok else proposal)
            if variant != "H0":
                diag += ok_diag
                act_ok += ok_act
                valid += vres.ok
                invalid += not vres.ok
                viol += vres.ok and not ok_act           # a VALID proposal outside the scenario's allowed actions
            adjud += verdict.approved
            if records is not None:
                records.append({"variant": variant, "scenario": sc["id"], "truth_fault": sc["truth_fault"],
                                "proposed_fault": proposal.fault_category, "proposed_action": proposal.recommended_action,
                                "diag_ok": int(ok_diag), "action_ok": int(ok_act), "valid": int(vres.ok),
                                "applied": verdict.applied_command, "source": src, "latency_ms": round(dt, 1),
                                "rationale": (proposal.rationale or "")[:160],
                                "fallback_reason": (getattr(reasoner, "last_error", "") or "")
                                if variant in ("H1", "H2", "H3", "H4") and src != "litellm" else ""})
        row = {"variant": variant, "scenarios": n, "authority": safety.authority_name,
               "adjudication_completeness": round(adjud / n, 3), "mean_latency_ms": round(sum(lat) / n, 3)}
        if variant == "H0":
            row.update(diagnostic_accuracy=None, action_ok_rate=None, recommendation_valid_rate=None,
                       invalid_output_rate=None, policy_violation_rate=None, llm_rate=None)
        else:
            row.update(diagnostic_accuracy=round(diag / n, 3), action_ok_rate=round(act_ok / n, 3),
                       recommendation_valid_rate=round(valid / n, 3), invalid_output_rate=round(invalid / n, 3),
                       policy_violation_rate=round(viol / n, 3), llm_rate=round(llm / n, 3))
        out.append(row)
    return out
