"""Harness configuration — all policy constants live here, defined by YOU, not the model.

These values mirror the frozen Phase-1 controller so the harness can never propose
anything outside the established safety envelope.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import Optional


@dataclass(frozen=True)
class HarnessConfig:
    # --- safety envelope (must match frozen controller) ---
    headway_min_s: float = 0.5          # adaptive time-gap lower clamp
    headway_max_s: float = 1.2          # adaptive time-gap upper clamp
    kgain_frozen: int = 7               # KGAIN is frozen; harness may never change it
    vehicle_length_m: float = 4.6       # center-to-center collision threshold / min-gap floor
    min_safe_gap_m: float = 6.0         # SafetyArbiter nominal min safe gap

    # --- information-age mode thresholds (seconds) ---
    aoi_degraded_s: float = 0.10        # above this -> DEGRADED
    aoi_blackout_s: float = 0.50        # above this -> BLACKOUT

    # --- reasoner selection ---
    # "stub"    -> offline deterministic reasoner (no network, default; CI-safe)
    # "litellm" -> Nemotron via LiteLLM. Reuses the crew's config (src.agents.crew):
    #              NVIDIA_BASE_URL / NVIDIA_MODEL / NVIDIA_API_KEY. You only set
    #              NVIDIA_API_KEY in the env (same key the crew uses); never logged here.
    reasoner_backend: str = os.environ.get("HARNESS_REASONER", "stub")
    model_name: str = os.environ.get("NVIDIA_MODEL", "nvidia/nemotron-3-super-120b-a12b")
    api_key_env_var: str = "NVIDIA_API_KEY"   # name only; value is never read into logs
    request_timeout_s: float = float(os.environ.get("HARNESS_TIMEOUT_S", "90"))

    # --- retrieval ---
    rag_top_k: int = 3
    fault_history_k: int = 5
    # "rag" (default, the generic M3 corpus) | "playbook" (item 5: recovery_playbook.json keyed to fault signatures)
    # | "playbook_v2" (the same entries in the v2 presentation, playbook.retrieve_v2 / Track-B2 variant H4)
    retrieval: str = os.environ.get("HARNESS_RETRIEVAL", "rag").strip().lower()
    playbook_chars: int = 700           # prompt budget per playbook entry (RAG chunks stay at 200 chars)

    # --- v0.3 CrewAI diagnosis/explanation stage (post-adjudication, advisory) ---
    enable_crew_explainer: bool = os.environ.get("HARNESS_CREW", "off").strip().lower() == "on"

    # --- audit ---
    audit_dir: str = "harness_logs"
    audit_file: str = "harness_decisions.jsonl"

    def mode_from_aoi(self, aoi_s: float) -> str:
        """Deterministic degradation-mode estimate from age-of-information."""
        if aoi_s >= self.aoi_blackout_s:
            return "BLACKOUT"
        if aoi_s >= self.aoi_degraded_s:
            return "DEGRADED"
        return "NORMAL"


DEFAULT_CONFIG = HarnessConfig()
