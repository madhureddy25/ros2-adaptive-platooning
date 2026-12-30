"""Print the RAW Nemotron response for a few scenarios, so we can see what the model
actually says and tune the prompt. No scoring, no fallback-hiding.

Usage:
    $env:NVIDIA_API_KEY must be valid (or in .env)
    python -m platoon_harness.inspect_llm
"""
from __future__ import annotations

import json
import os

from .config import HarnessConfig
from .reasoner import _nvidia_constants, SYSTEM_PROMPT
from .scenarios import SCENARIOS
from .telemetry import build_incident_context


def main() -> int:
    cfg = HarnessConfig()
    base_url, model, api_key = _nvidia_constants()
    print(f"model = {model}")
    if not api_key:
        print("NVIDIA_API_KEY not set; nothing to inspect."); return 2
    from openai import OpenAI
    client = OpenAI(base_url=base_url, api_key=api_key, timeout=cfg.request_timeout_s)

    think = os.environ.get("PLATOONX_NEMOTRON_THINKING", "off").strip().lower()
    maxtok = int(os.environ.get("PLATOONX_LLM_MAXTOK", "4096"))
    sys_content = (f"detailed thinking {think}\n" + SYSTEM_PROMPT) if "nemotron" in model.lower() else SYSTEM_PROMPT

    for sc in SCENARIOS[:3]:
        ctx = build_incident_context(
            t=0.0, states=sc["states"], comm=sc["comm"],
            spacing_error_m=sc["spacing_error_m"], active_controller="cacc",
            recent_faults=sc.get("recent_faults"), config=cfg)
        user = {"incident": ctx.to_prompt_dict(), "playbook": [], "recent_faults": []}
        print("\n" + "=" * 70)
        print(f"{sc['id']}  (truth_fault={sc['truth_fault']}, allowed={sc['allowed_actions']})")
        try:
            resp = client.chat.completions.create(
                model=model,
                messages=[{"role": "system", "content": sys_content},
                          {"role": "user", "content": json.dumps(user)}],
                max_tokens=maxtok, temperature=0.0)
            ch = resp.choices[0]
            text = getattr(ch.message, "content", None) or getattr(ch.message, "reasoning_content", None)
            fr = getattr(ch, "finish_reason", "?")
            print(f"finish_reason = {fr}")
            from .reasoner import _parse_obj
            parsed = _parse_obj(text or "")
            print(f"PARSED JSON  = {parsed}")
            print(f"RAW (last 400 chars): ...{(text or '')[-400:]}")
        except Exception as e:
            print(f"ERROR: {type(e).__name__}: {str(e)[:200]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
