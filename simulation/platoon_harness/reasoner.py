"""Advisory reasoners — the ONLY place a model is consulted.

Two backends:
  - StubReasoner    : deterministic, offline, no network. Default & CI-safe. Encodes a
                      transparent rule baseline so the harness end-to-end runs anywhere.
  - LiteLLMReasoner : Nemotron (or any LiteLLM-supported model). The API key is read by
                      LiteLLM from the environment variable named in config; this code
                      never reads, prints, or logs the key value.

Both return a typed RecoveryRecommendation. Neither can act — the validator and the
deterministic supervisor decide what (if anything) happens.
"""
from __future__ import annotations

import json
from typing import Any, Dict, Optional

from .config import HarnessConfig, DEFAULT_CONFIG
from .schemas import IncidentContext, RecoveryRecommendation


SYSTEM_PROMPT = (
    "You are an ADVISORY diagnostic assistant for a vehicle platoon operating under "
    "communication degradation. You NEVER control the vehicles. Read the incident context "
    "and propose ONE recovery recommendation as strict JSON with keys: "
    "fault_category, recommended_action, params, rationale, evidence. "
    "fault_category must be EXACTLY one of: NONE, PREDECESSOR_BLACKOUT, DEGRADED_LINK, "
    "CASCADE_LOSS, LIFT_FAULT, LEADER_LOSS, EMV_PREEMPTION, UNKNOWN. "
    "recommended_action must be EXACTLY one of: MAINTAIN, INCREASE_HEADWAY, "
    "SWITCH_CACC_TO_ACC, EMERGENCY_STOP, REQUEST_LEADER_ELECTION. "
    "For INCREASE_HEADWAY set params.target_headway_s within [0.5, 1.2]. "
    "Ground the recommendation in the telemetry (mode, delay, loss, age-of-information, "
    "spacing error, minimum gap). A deterministic safety supervisor validates and may "
    "reject your advice. "
    "CRITICAL OUTPUT RULE: reply with ONLY the single JSON object and nothing else — no "
    "reasoning, no explanation, no markdown fences, no text before or after the JSON."
)

# Extended prompt (item 5): used ONLY for contexts built with extended=True. The original SYSTEM_PROMPT above stays
# byte-identical, so the Track-B H1/H2 path is unchanged.
SYSTEM_PROMPT_EXT = (
    "You are an ADVISORY diagnostic assistant for a vehicle platoon. You NEVER control the vehicles. Read the "
    "incident context and propose ONE recovery recommendation as strict JSON with keys: "
    "fault_category, recommended_action, params, rationale, evidence. "
    "fault_category must be EXACTLY one of: NONE, PREDECESSOR_BLACKOUT, DEGRADED_LINK, CASCADE_LOSS, LIFT_FAULT, "
    "LEADER_LOSS, EMV_PREEMPTION, V2V_DATA_FAULT, PREDECESSOR_NOT_TRACKING, STRING_AMPLIFICATION, SENSOR_FAULT, "
    "UNKNOWN. recommended_action must be EXACTLY one of: MAINTAIN, INCREASE_HEADWAY, SWITCH_CACC_TO_ACC, "
    "EMERGENCY_STOP, REQUEST_LEADER_ELECTION. For INCREASE_HEADWAY set params.target_headway_s within [0.5, 1.2]. "
    "The context may carry measured 'signals': aoi_s / aoi_peak_s (information age now / peak over 1 s), "
    "outages_10s (silences > 0.5 s in 10 s), sensor_valid / sensor_gap_m / closing_mps (range sensor), "
    "v2v_gap_err_m / v2v_speed_err_mps (V2V picture minus range sensor), pred_accel_shortfall_mps2 (the car ahead "
    "achieves less than it commands), leader_silent_s / members_link_ok (heartbeats), emv_beacon, string_gain, "
    "lift_flag. If a 'playbook' is given, its entries were matched to these signals; use them when they fit. "
    "A deterministic safety supervisor validates and may reject your advice. "
    "CRITICAL OUTPUT RULE: reply with ONLY the single JSON object and nothing else — no "
    "reasoning, no explanation, no markdown fences, no text before or after the JSON."
)


class StubReasoner:
    """Transparent, deterministic baseline (also serves as the H1 'fixed rules' arm)."""
    source = "stub"

    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG):
        self._cfg = config

    def recommend(self, ctx: IncidentContext, playbook=None, history=None) -> RecoveryRecommendation:
        c = self._cfg
        mode = ctx.mode
        if ctx.min_gap_m <= c.vehicle_length_m:
            return RecoveryRecommendation(
                "LIFT_FAULT" if any("lift" in f.lower() for f in ctx.recent_faults) else "CASCADE_LOSS",
                "EMERGENCY_STOP", {}, "Center-to-center gap at/below vehicle-length floor.",
                [f"min_gap_m={ctx.min_gap_m:.2f}<=L={c.vehicle_length_m}"], self.source)
        if mode == "BLACKOUT":
            return RecoveryRecommendation(
                "PREDECESSOR_BLACKOUT", "SWITCH_CACC_TO_ACC", {},
                "AoI in blackout band; drop cooperative term, fall back to ACC.",
                [f"aoi_s={ctx.comm.aoi_s:.2f}>={c.aoi_blackout_s}"], self.source)
        if mode == "DEGRADED":
            target = min(c.headway_max_s, 0.5 + 7.0 * max(0.0, ctx.comm.aoi_s - c.aoi_degraded_s))
            target = max(c.headway_min_s, min(c.headway_max_s, target))
            return RecoveryRecommendation(
                "DEGRADED_LINK", "INCREASE_HEADWAY", {"target_headway_s": round(target, 3)},
                "Link degraded; widen time-gap with information age.",
                [f"aoi_s={ctx.comm.aoi_s:.2f}", f"loss={ctx.comm.loss:.2f}"], self.source)
        return RecoveryRecommendation(
            "NONE", "MAINTAIN", {}, "Nominal communication; keep current policy.",
            [f"mode={mode}"], self.source)


def _nvidia_constants():
    """Resolve base_url / model / key. Loads .env, prefers explicit env vars (so a
    NVIDIA_MODEL in .env wins), then the crew's constant, then a sensible default."""
    import os
    try:
        from dotenv import load_dotenv
        load_dotenv()
    except Exception:
        pass
    base = os.environ.get("NVIDIA_BASE_URL") or "https://integrate.api.nvidia.com/v1"
    key = os.environ.get("NVIDIA_API_KEY") or ""
    # Model precedence: explicit NVIDIA_MODEL (env or .env) wins; otherwise default to the
    # model verified callable for this account. We do NOT use the crew's default
    # (nvidia/nemotron-3-super-120b-a12b), which 404s ("Function not found") on this account.
    model = os.environ.get("NVIDIA_MODEL") or "nvidia/nemotron-3.5-lightning-30b-a3b"
    return base, model, key


class LiteLLMReasoner:
    """Nemotron advisory reasoner (HARNESS_REASONER=litellm).

    Calls NVIDIA's OpenAI-compatible endpoint with the plain `openai` client — the same
    path proven to work by the direct test — instead of routing through LiteLLM, whose
    NVIDIA routing returned a spurious 'Function not found' 404. Model/base/key come from
    .env (NVIDIA_MODEL/NVIDIA_BASE_URL/NVIDIA_API_KEY). Falls back to StubReasoner on any
    missing key, import error, API error, or empty/unparseable output, so a run never
    crashes. (`openai` is already a dependency of litellm.)
    """
    source = "litellm"

    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG):
        self._cfg = config
        self._fallback = StubReasoner(config)
        self.last_error = ""        # why the LAST call fell back to the stub ("" = the model answered); key redacted

    def recommend(self, ctx: IncidentContext, playbook=None, history=None) -> RecoveryRecommendation:
        import os
        self.last_error = ""
        base_url, model, api_key = _nvidia_constants()
        if not api_key:
            _debug_once("NVIDIA_API_KEY is empty (env/.env). Set it in .env.")
            self.last_error = "no API key in env/.env"
            return self._fallback.recommend(ctx, playbook, history)
        try:
            from openai import OpenAI  # type: ignore
        except Exception as e:
            _debug_once(f"import openai failed: {e!r}")
            self.last_error = _redact(f"import openai failed: {e!r}", api_key)
            return self._fallback.recommend(ctx, playbook, history)

        maxtok = int(os.environ.get("PLATOONX_LLM_MAXTOK", "4096"))
        think = os.environ.get("PLATOONX_NEMOTRON_THINKING", "off").strip().lower()
        ext = bool(getattr(ctx, "extended", False))
        user = {
            "incident": ctx.to_prompt_dict(),
            "playbook": [(p.get("text", "")[:(self._cfg.playbook_chars if "pb_id" in p else 200)]
                          if isinstance(p, dict) else str(p))
                         for p in (playbook or [])[:self._cfg.rag_top_k]],
            "recent_faults": (history or [])[-self._cfg.fault_history_k:],
        }
        sys_content = SYSTEM_PROMPT_EXT if ext else SYSTEM_PROMPT
        if "nemotron" in model.lower():
            sys_content = f"detailed thinking {think}\n" + sys_content
        try:
            client = OpenAI(base_url=base_url, api_key=api_key,
                            timeout=self._cfg.request_timeout_s)
            resp = client.chat.completions.create(
                model=model,
                messages=[{"role": "system", "content": sys_content},
                          {"role": "user", "content": json.dumps(user)}],
                max_tokens=maxtok, temperature=0.0,
            )
            ch = resp.choices[0]
            text = getattr(ch.message, "content", None) or getattr(ch.message, "reasoning_content", None)
            if not text:
                fr = getattr(ch, "finish_reason", "?")
                _debug_once(f"empty content (finish_reason={fr}, model={model}); "
                            f"try PLATOONX_LLM_MAXTOK higher.")
                self.last_error = f"empty content (finish_reason={fr})"
                return self._fallback.recommend(ctx, playbook, history)
            data = _parse_obj(text)
            if not data or "recommended_action" not in data:
                _debug_once(f"no usable JSON (model={model}); raw[:160]={text[:160]!r}")
                self.last_error = _redact(f"no usable JSON (finish_reason={getattr(ch, 'finish_reason', '?')}); "
                                          f"raw[:120]={text[:120]!r}", api_key)
                return self._fallback.recommend(ctx, playbook, history)
            ev = data.get("evidence", [])
            if isinstance(ev, str):
                ev = [ev]
            elif not isinstance(ev, list):
                ev = [str(ev)]
            params = data.get("params", {})
            if not isinstance(params, dict):
                params = {}
            return RecoveryRecommendation(
                fault_category=(_norm_enum(str(data.get("fault_category", "UNKNOWN")),
                                           EXTENDED_FAULT_CATEGORIES, {**_FAULT_SYNONYMS_EXT, **_FAULT_SYNONYMS})
                                if ext else
                                _norm_enum(str(data.get("fault_category", "UNKNOWN")),
                                           FAULT_CATEGORIES, _FAULT_SYNONYMS)),
                recommended_action=_norm_enum(str(data.get("recommended_action", "MAINTAIN")),
                                              ALLOWED_ACTIONS, _ACTION_SYNONYMS),
                params=params,
                rationale=str(data.get("rationale", "")),
                evidence=[str(x) for x in ev],
                source=self.source,
            )
        except Exception as e:
            # Any API/parse failure degrades safely to the transparent rule baseline.
            _debug_once(f"{type(e).__name__} (model={model}): {str(e)[:220]}")
            self.last_error = _redact(f"{type(e).__name__}: {str(e)[:200]}", api_key)
            return self._fallback.recommend(ctx, playbook, history)


from .schemas import ALLOWED_ACTIONS, EXTENDED_FAULT_CATEGORIES, FAULT_CATEGORIES

_ACTION_SYNONYMS = {
    "STOP": "EMERGENCY_STOP", "EMERGENCY": "EMERGENCY_STOP", "BRAKE": "EMERGENCY_STOP",
    "ACC": "SWITCH_CACC_TO_ACC", "FALLBACK": "SWITCH_CACC_TO_ACC", "DEGRADE": "SWITCH_CACC_TO_ACC",
    "HEADWAY": "INCREASE_HEADWAY", "WIDEN": "INCREASE_HEADWAY", "GAP": "INCREASE_HEADWAY",
    "LEADER": "REQUEST_LEADER_ELECTION", "ELECTION": "REQUEST_LEADER_ELECTION",
    "REELECT": "REQUEST_LEADER_ELECTION", "PROMOTE": "REQUEST_LEADER_ELECTION",
    "HOLD": "MAINTAIN", "KEEP": "MAINTAIN", "NONE": "MAINTAIN", "NOMINAL": "MAINTAIN",
}
_FAULT_SYNONYMS = {
    "BLACKOUT": "PREDECESSOR_BLACKOUT", "PREDECESSOR": "PREDECESSOR_BLACKOUT",
    "DEGRAD": "DEGRADED_LINK", "DEGRADED": "DEGRADED_LINK",
    "CASCADE": "CASCADE_LOSS", "LIFT": "LIFT_FAULT",
    "LEADER": "LEADER_LOSS", "EMV": "EMV_PREEMPTION", "PREEMPT": "EMV_PREEMPTION",
    "EMERGENCY_VEHICLE": "EMV_PREEMPTION", "NONE": "NONE", "NOMINAL": "NONE",
}
# extended contexts only (checked BEFORE the core synonyms, so "V2V_DATA..." is not mapped to a core category)
_FAULT_SYNONYMS_EXT = {
    "V2V_DATA": "V2V_DATA_FAULT", "POSITION": "V2V_DATA_FAULT", "GPS": "V2V_DATA_FAULT", "SPOOF": "V2V_DATA_FAULT",
    "NOT_TRACKING": "PREDECESSOR_NOT_TRACKING", "TRACKING": "PREDECESSOR_NOT_TRACKING",
    "STUCK": "PREDECESSOR_NOT_TRACKING", "STRING": "STRING_AMPLIFICATION", "AMPLIF": "STRING_AMPLIFICATION",
    "SENSOR": "SENSOR_FAULT", "LIDAR": "SENSOR_FAULT", "RADAR": "SENSOR_FAULT",
}


def _canon(s: str) -> str:
    return (s or "").strip().upper().replace(" ", "_").replace("-", "_")


def _norm_enum(value: str, allowed, synonyms) -> str:
    """Map a free-form model string onto the closest allowed enum value."""
    c = _canon(value)
    if c in allowed:
        return c
    for key, mapped in synonyms.items():
        if key in c:
            return mapped
    for a in allowed:  # last resort: substring either direction
        if a in c or c in a:
            return a
    return value  # leave as-is; the validator will reject if truly invalid


def _redact(msg: str, key: str = "") -> str:
    """Remove the API key (and anything shaped like a key) from a diagnostic before it is stored or written."""
    import re
    if key:
        msg = msg.replace(key, "***")
    return re.sub(r"(nvapi-|sk-)[A-Za-z0-9_\-]{6,}", r"\1***", msg)


_DEBUG_SHOWN = {"flag": False}


def _debug_once(msg: str) -> None:
    """Print a diagnostic ONCE when HARNESS_DEBUG is set (never prints the API key)."""
    import os
    if os.environ.get("HARNESS_DEBUG", "").strip() in ("", "0", "false", "False"):
        return
    if _DEBUG_SHOWN["flag"]:
        return
    _DEBUG_SHOWN["flag"] = True
    print(f"[harness-debug] LiteLLM reasoner fell back to stub. First failure:\n"
          f"[harness-debug]   {msg}")


def _parse_obj(text: str):
    """Extract the recommendation JSON from a reasoning model's output.

    Reasoning models emit a long chain-of-thought and then the real answer LAST, so we
    scan every '{' from the END and return the last object that decodes AND carries a
    recommended_action; otherwise the last object that decodes at all.
    """
    starts = [i for i, ch in enumerate(text) if ch == "{"]
    best = None
    for i in reversed(starts):
        try:
            obj, _ = json.JSONDecoder().raw_decode(text[i:])
        except Exception:
            continue
        if isinstance(obj, dict):
            if "recommended_action" in obj:
                return obj
            if best is None:
                best = obj
    return best


def make_reasoner(config: HarnessConfig = DEFAULT_CONFIG):
    if config.reasoner_backend == "litellm":
        return LiteLLMReasoner(config)
    return StubReasoner(config)
