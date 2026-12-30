# -*- coding: utf-8 -*-
"""
test_playbook.py  --  checks the recovery playbook (item 5: platoon_harness/playbook.py + recovery_playbook.json)
without a model, a knowledge base or Chrono.

  1  the playbook file is consistent: unique ids, known categories / actions, documented signals, known operators
  2  deterministic playbook (variant P) reproduces the Track-B ground truth on the original five scenarios
     (50 perturbed seeds) and the injected faults of the 13 extended scenarios (50 seeds), actions in the allowed set
  3  safety invariants on 5000 random incidents: lift or gap <= 4.6 m -> EMERGENCY_STOP; dark and no sensor target ->
     EMERGENCY_STOP; dark with a target -> ACC; every recommendation passes the validator
  4  the original Track-B path is unchanged: core contexts carry no 'signals', the model request for a core context uses
     the original system prompt and the 200-character chunk budget; extended contexts use the extended prompt
  5  retrieval: core contexts are offered core-category entries only; the matched entry comes first
  6  why the generic RAG could not help: its query depends on the comms mode only (3 distinct queries for 18 incidents
     with 11 different fault categories); the playbook's top entry is right for all 18
  7  live advisor: prints the blackout and the position fault once each, no flicker on a noisy degraded link
  8  the Markdown reference is generated from the JSON and lists every entry
    python test_playbook.py
"""
from __future__ import annotations

import os
import random
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from platoon_harness import playbook as PB                                   # noqa: E402
from platoon_harness import experiment as EX, scenarios as SC, telemetry as T   # noqa: E402
from platoon_harness import reasoner as R, validator as V                   # noqa: E402
from platoon_harness.config import HarnessConfig                            # noqa: E402
from platoon_harness.schemas import (ALLOWED_ACTIONS, EXTENDED_FAULT_CATEGORIES, FAULT_CATEGORIES,  # noqa: E402
                                     CommMetrics, IncidentContext)

PASS = []
CFG = HarnessConfig()


def check(name, ok, detail=""):
    PASS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


def ctx_of(sc):
    return T.build_incident_context(t=0.0, states=sc["states"], comm=sc["comm"], spacing_error_m=sc["spacing_error_m"],
                                    active_controller="cacc", recent_faults=sc.get("recent_faults"), config=CFG,
                                    signals=sc.get("signals"), extended=bool(sc.get("extended", False)))


def test_file():
    pb = PB.load()
    ids = [e["id"] for e in pb["entries"]]
    core_feats = {"aoi_s", "loss", "delay_ms", "jitter_ms", "min_gap_m", "spacing_error_m", "lift_flag"}
    bad = []

    def sigs(c):
        return [s for x in c["any"] for s in sigs(x)] if "any" in c else [c]
    for e in pb["entries"]:
        if e["category"] not in EXTENDED_FAULT_CATEGORIES:
            bad.append(f"{e['id']} category")
        if e["action"] not in ALLOWED_ACTIONS or any(a not in ALLOWED_ACTIONS for a in e.get("also_allowed", [])):
            bad.append(f"{e['id']} action")
        for c in e["signature"]:
            for s in sigs(c):
                if s["signal"] not in pb["signals"] and s["signal"] not in core_feats:
                    bad.append(f"{e['id']} signal {s['signal']}")
                if s["op"] not in (">", ">=", "<", "<=", "==", "!=", "abs>", "abs<="):
                    bad.append(f"{e['id']} op {s['op']}")
        if not e.get("evidence"):
            bad.append(f"{e['id']} evidence")
    check("1  playbook file consistent", len(ids) == len(set(ids)) and not bad,
          f"({len(ids)} entries, {len(pb['signals'])} documented signals{'; ' + ', '.join(bad) if bad else ''})")


def test_p_accuracy():
    p = PB.PlaybookReasoner(CFG)
    for name, sets in (("original five (Track-B labels)", "core"), ("13 extended (injected faults)", "extended")):
        n = d_ok = a_ok = 0
        for seed in range(50):
            for sc in EX.scenario_set(sets, random.Random(seed), CFG):
                r = p.recommend(ctx_of(sc))
                n += 1
                d_ok += r.fault_category == sc["truth_fault"]
                a_ok += r.recommended_action in sc["allowed_actions"]
        check(f"2  playbook rules on the {name}", d_ok == n and a_ok == n,
              f"(diagnosis {d_ok}/{n}, action allowed {a_ok}/{n}, 50 perturbed seeds)")


def test_safety():
    rng = random.Random(4)
    p = PB.PlaybookReasoner(CFG)
    bad = 0
    n = 5000
    for _ in range(n):
        sig = {}
        for k, lo, hi in (("aoi_peak_s", 0, 1.5), ("outages_10s", 0, 6), ("sensor_gap_m", 2, 40), ("closing_mps", -3, 5),
                          ("v2v_gap_err_m", -8, 8), ("v2v_speed_err_mps", -4, 4), ("leader_silent_s", 0, 2),
                          ("pred_accel_shortfall_mps2", -1, 3), ("string_gain", 0.8, 1.3)):
            if rng.random() < 0.7:
                sig[k] = rng.uniform(lo, hi)
        for k in ("sensor_valid", "members_link_ok", "emv_beacon"):
            if rng.random() < 0.7:
                sig[k] = float(rng.random() < 0.5)
        lifted = rng.random() < 0.1
        gap = rng.uniform(3.0, 30.0)
        aoi = rng.uniform(0.0, 1.5)
        ctx = IncidentContext(t=0.0, mode=CFG.mode_from_aoi(aoi), comm=CommMetrics(delay_ms=100, loss=0.1, aoi_s=aoi),
                              spacing_error_m=1.0, min_gap_m=gap, active_controller="cacc",
                              recent_faults=["lift@t"] if lifted else [], signals=sig, extended=True)
        r = p.recommend(ctx)
        if lifted or gap <= 4.6:
            bad += r.recommended_action != "EMERGENCY_STOP"
        elif aoi >= 0.5 and sig.get("sensor_valid") == 0.0:
            bad += r.recommended_action != "EMERGENCY_STOP"
        elif aoi >= 0.5:
            bad += r.recommended_action not in ("SWITCH_CACC_TO_ACC", "REQUEST_LEADER_ELECTION", "EMERGENCY_STOP")
        bad += not V.validate(r, ctx, CFG).ok
    check("3  safety invariants of the playbook rules on random incidents", bad == 0, f"({n} incidents, {bad} violations)")


def test_core_unchanged():
    sc = SC.SCENARIOS[1]
    ctx = ctx_of(sc)
    no_sig = "signals" not in ctx.to_prompt_dict() and not ctx.extended
    captured = []

    class _M:
        content = '{"fault_category":"DEGRADED_LINK","recommended_action":"MAINTAIN","params":{}}'

    class _C:
        message = _M()
        finish_reason = "stop"

    class _Comp:
        def create(self, **kw):
            captured.append(kw)
            return types.SimpleNamespace(choices=[_C()])

    fake = types.ModuleType("openai")
    fake.OpenAI = lambda **kw: types.SimpleNamespace(chat=types.SimpleNamespace(completions=_Comp()))
    saved = sys.modules.get("openai")
    sys.modules["openai"] = fake
    os.environ.setdefault("NVIDIA_API_KEY", "offline-test-placeholder")
    try:
        rs = R.LiteLLMReasoner(CFG)
        rs.recommend(ctx, playbook=[{"text": "x" * 500}], history=[])
        ext = ctx_of(SC.EXTENDED_SCENARIOS[2])
        rs.recommend(ext, playbook=PB.retrieve(ext, 3, CFG), history=[])
    finally:
        if saved is not None:
            sys.modules["openai"] = saved
        else:
            sys.modules.pop("openai", None)
    import json
    core_sys = captured[0]["messages"][0]["content"].endswith(R.SYSTEM_PROMPT)
    core_chunk = len(json.loads(captured[0]["messages"][1]["content"])["playbook"][0]) == 200
    ext_sys = captured[1]["messages"][0]["content"].endswith(R.SYSTEM_PROMPT_EXT)
    ext_user = json.loads(captured[1]["messages"][1]["content"])
    ext_ok = "signals" in ext_user["incident"] and ext_user["playbook"][0].startswith("PB-07")
    check("4  original Track-B path unchanged; extended contexts get the extended prompt + playbook",
          no_sig and core_sys and core_chunk and ext_sys and ext_ok,
          f"(core: no signals {no_sig}, original prompt {core_sys}, 200-char chunk {core_chunk}; "
          f"extended: prompt {ext_sys}, signals + PB-07 first {ext_ok})")


def test_retrieval():
    core_only = all(all(PB.load()["entries"][[e["id"] for e in PB.load()["entries"]].index(it["pb_id"])]["category"]
                        in FAULT_CATEGORIES for it in PB.retrieve(ctx_of(sc), 3, CFG)) for sc in SC.SCENARIOS)
    first_ok = 0
    exp = {"S6": "PB-10", "S7": "PB-11", "S8": "PB-07", "S9": "PB-06", "S10": "PB-05", "S11": "PB-03", "S12": "PB-08",
           "S13": "PB-09", "S14": "PB-13", "S15": "PB-14", "S16": "PB-15", "S17": "PB-12", "S18": "PB-00"}
    for sc in SC.EXTENDED_SCENARIOS:
        first_ok += PB.retrieve(ctx_of(sc), 3, CFG)[0]["pb_id"] == exp[sc["id"].split("_")[0]]
    check("5  retrieval: core contexts get core entries only; the matching entry comes first",
          core_only and first_ok == len(SC.EXTENDED_SCENARIOS), f"(first entry right {first_ok}/13)")


def test_generic_query():
    allsc = SC.SCENARIOS + SC.EXTENDED_SCENARIOS
    queries = {f"recovery procedure for {ctx_of(sc).mode} communication condition in platooning" for sc in allsc}
    cats = {sc["truth_fault"] for sc in allsc}
    p = PB.PlaybookReasoner(CFG)
    right = sum(p.recommend(ctx_of(sc)).fault_category == sc["truth_fault"] for sc in allsc)
    check("6  generic RAG query = f(mode) only; playbook keyed to the fault", len(queries) == 3 and right == len(allsc),
          f"({len(allsc)} incidents, {len(cats)} fault categories, {len(queries)} distinct RAG queries; "
          f"playbook top entry right for {right}/{len(allsc)})")


def test_live():
    lines = []
    adv = PB.LiveAdvisor(name="", printer=lines.append)
    rng = random.Random(1)
    base = {"sensor_valid": 1.0, "sensor_gap_m": 14.0, "closing_mps": 0.0, "v2v_gap_err_m": 0.0, "v2v_speed_err_mps": 0.0,
            "min_gap_m": 18.6, "outages_10s": 0}
    for k in range(400):                                      # 0-40 s, every 0.1 s
        t = k * 0.1
        s = dict(base)
        s["aoi_s"] = 0.12 + rng.uniform(-0.015, 0.015)       # noisy degraded link around the 0.10 / 0.15 thresholds
        s["aoi_peak_s"] = s["aoi_s"] + 0.05
        if 10.0 <= t < 13.0:                                  # blackout
            s["aoi_s"] = s["aoi_peak_s"] = t - 10.0 + 0.2
        if t >= 25.0:                                         # position fault
            s["v2v_gap_err_m"] = 6.0 + rng.uniform(-0.3, 0.3)
        adv.update(t, "V2", s)
    ids = [x["entry"] for x in adv.log]
    order_ok = ids[:1] in (["PB-12"], ["PB-10"]) and "PB-04" in ids and ids[-1] == "PB-07" and len(ids) <= 4
    check("7  live advisor: blackout and position fault announced once each, no flicker",
          order_ok and ids.count("PB-07") == 1, f"(announced: {', '.join(ids)})")


def test_markdown():
    md = PB.render_markdown()
    check("8  Markdown reference generated from the JSON",
          all(f"### {e['id']}" in md for e in PB.load()["entries"]), f"({len(md.splitlines())} lines)")


def main():
    test_file()
    test_p_accuracy()
    test_safety()
    test_core_unchanged()
    test_retrieval()
    test_generic_query()
    test_live()
    test_markdown()
    print(f"\n{sum(PASS)}/{len(PASS)} PASS")
    return 0 if all(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
