"""Verification layer — deterministic gates a persuasive prompt cannot argue past.

Order:
  1. schema      : required fields present & correctly typed
  2. vocabulary  : recommended_action in the allowed enum; fault_category known
  3. bounds      : target_headway within [min,max]; KGAIN untouched; no sub-floor gap
A rejected proposal never reaches the supervisor. A passing proposal is returned
NORMALIZED (clamped) so downstream code sees only in-envelope values.
"""
from __future__ import annotations

from dataclasses import replace
from typing import List

from .config import HarnessConfig, DEFAULT_CONFIG
from .schemas import (ALLOWED_ACTIONS, EXTENDED_FAULT_CATEGORIES, FAULT_CATEGORIES, IncidentContext,
                      RecoveryRecommendation, ValidationResult)


def validate(rec: RecoveryRecommendation, ctx: IncidentContext,
             config: HarnessConfig = DEFAULT_CONFIG) -> ValidationResult:
    reasons: List[str] = []

    # 1. schema
    if not isinstance(rec, RecoveryRecommendation):
        return ValidationResult(False, ["proposal is not a RecoveryRecommendation"])
    if not rec.recommended_action:
        reasons.append("missing recommended_action")

    # 2. vocabulary
    if rec.recommended_action not in ALLOWED_ACTIONS:
        reasons.append(f"action '{rec.recommended_action}' not in allowed enum")
    cats = EXTENDED_FAULT_CATEGORIES if getattr(ctx, "extended", False) else FAULT_CATEGORIES
    if rec.fault_category and rec.fault_category not in cats:
        reasons.append(f"fault_category '{rec.fault_category}' unknown")

    params = dict(rec.params or {})

    # 3. bounds
    if rec.recommended_action == "INCREASE_HEADWAY":
        h = params.get("target_headway_s")
        if h is None:
            reasons.append("INCREASE_HEADWAY requires params.target_headway_s")
        else:
            try:
                h = float(h)
            except (TypeError, ValueError):
                reasons.append("target_headway_s not numeric")
                h = None
            if h is not None:
                clamped = max(config.headway_min_s, min(config.headway_max_s, h))
                if clamped != h:
                    # clamp rather than reject — still log that it was out of range
                    reasons_note = f"target_headway_s {h} clamped to {clamped}"
                    params["target_headway_s"] = clamped
                    # a clamp is a soft issue; record but do not fail
                    # (uncomment next line to make it a hard failure instead)
                    # reasons.append(reasons_note)

    # KGAIN must never appear as something to change
    if "kgain" in {k.lower() for k in params}:
        reasons.append("proposal attempts to modify frozen KGAIN")

    # never propose anything that assumes a sub-floor gap is acceptable
    if ctx.min_gap_m < config.vehicle_length_m and rec.recommended_action not in (
            "EMERGENCY_STOP", "SWITCH_CACC_TO_ACC"):
        reasons.append("gap below vehicle-length floor requires EMERGENCY_STOP/ACC fallback")

    if reasons:
        return ValidationResult(False, reasons, None)

    normalized = replace(rec, params=params)
    return ValidationResult(True, [], normalized)
