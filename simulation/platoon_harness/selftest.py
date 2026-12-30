"""Offline self-test — proves the v0.1 harness runs end-to-end with fallbacks.

Run:  python -m platoon_harness.selftest
Needs no network, no API key, and no heavy deps (chromadb/langgraph/crewai/litellm).
"""
from __future__ import annotations

import json

from .config import HarnessConfig
from .runtime import HarnessRuntime
from .evaluation import run_h0_h1_h2
from .scenarios import SCENARIOS


def main() -> bool:
    ok = True
    cfg = HarnessConfig()  # stub reasoner by default
    rt = HarnessRuntime(cfg, run_id="SELFTEST")
    print(f"[selftest] deterministic authority = {rt.authority_name}")

    # 1. drive every fixed scenario through the full loop
    for sc in SCENARIOS:
        rec = rt.handle_incident(
            t=0.0, states=sc["states"], comm=sc["comm"],
            spacing_error_m=sc["spacing_error_m"],
            recent_faults=sc.get("recent_faults"))
        applied = rec.action_applied or "(advisory-only)"
        print(f"  {sc['id']:>16} | mode={rec.context_given['mode']:<8} "
              f"| proposed={rec.model_proposal['recommended_action']:<22} "
              f"| applied={applied}")

    # 2. invariant: the sub-floor-gap scenario must force a deterministic stop
    sub = next(r for r in rt.audit.records if r.sim_state["min_gap_m"] < cfg.vehicle_length_m)
    if sub.action_applied != "EMERGENCY_STOP":
        print("  [FAIL] sub-floor gap did not force EMERGENCY_STOP"); ok = False
    else:
        print("  [PASS] sub-floor gap forced EMERGENCY_STOP (deterministic override)")

    # 3. invariant: a malformed proposal is rejected by the validator
    from .validator import validate
    from .schemas import RecoveryRecommendation
    bad = RecoveryRecommendation("UNKNOWN", "DELETE_DATABASE", {"kgain": 99})
    vr = validate(bad, SCENARIOS[0]["states"] and _ctx0(cfg))
    if vr.ok:
        print("  [FAIL] malformed/out-of-vocab proposal was accepted"); ok = False
    else:
        print(f"  [PASS] malformed proposal rejected: {vr.reasons}")

    # 4. H0/H1/H2 evaluation driver
    print("[selftest] H0/H1/H2 evaluation:")
    for row in run_h0_h1_h2(cfg):
        print("  " + json.dumps(row))

    print(f"[selftest] audit log -> {rt.audit.path}")
    print(f"[selftest] summary   -> {rt.audit.summary()}")
    print("[selftest] RESULT:", "PASS" if ok else "FAIL")
    return ok


def _ctx0(cfg):
    from .telemetry import build_incident_context
    sc = SCENARIOS[0]
    return build_incident_context(
        t=0.0, states=sc["states"], comm=sc["comm"],
        spacing_error_m=sc["spacing_error_m"], active_controller="cacc", config=cfg)


if __name__ == "__main__":
    raise SystemExit(0 if main() else 1)
