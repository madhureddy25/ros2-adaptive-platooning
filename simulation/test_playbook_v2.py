# -*- coding: utf-8 -*-
"""
test_playbook_v2.py  --  checks the playbook v2 presentation (variant H4, playbook.retrieve_v2) and that everything
published before it is unchanged. No model, no network, no knowledge base, nothing written to the project.

  1  unchanged: retrieve(), the H0/H1/H3/P records (stub), the exact H1/H3 model requests and the Track-B H0/H1/H2
     results reproduce the fingerprints taken from the code before v2 (2026-11-30)
  2  retrieve_v2 on 50 perturbed seeds x 18 incidents: #1 is always the entry the deterministic variant P recommends;
     the nominal catch-all (NONE) never appears next to a fault entry that fully matches; nominal incidents get PB-00
     first; every condition carries [met] / [NOT met]; partial matches say so
  3  the three Track-B2 failure cases: S4 PB-02 first and no PB-00; S13 PB-09 first, no PB-00, PB-07 marked partial
     with its gap condition NOT met; S9 PB-06 #1 and PB-12 #2 'lower priority'
  4  the H4 request: top-level recent_faults = the incident's own (['lift@t'] for S4), entry #1 survives the 700-char
     budget, core contexts keep the original system prompt, extended ones the extended prompt
  5  fallback reasons are recorded (empty content, no JSON, exception) with the key redacted; '' when the model answers
  6  run_variants records carry fallback_reason (filled for model variants that fell back, empty for H0 / P)
  7  experiment.run2(seed_start=10) runs seeds 10.. and writes the new column (temporary folder)
  8  runtime retrieval 'playbook_v2' returns the v2 entries; 'playbook' still returns retrieve()
  9  reasoner=litellm in a python without 'openai': the run stops before writing any file (the nemotron_v2 attempt
     of 2026-11-30 ran in conda base and sent all 360 model calls to the stub)
 10  reasoner=litellm but every model call fails: the run stops after the first seed and says why
    python test_playbook_v2.py
"""
from __future__ import annotations

import csv
import dataclasses
import hashlib
import json
import os
import random
import shutil
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from platoon_harness import playbook as PB                                   # noqa: E402
from platoon_harness import evaluation as EV, experiment as EX, reasoner as R  # noqa: E402
from platoon_harness import knowledge as KN                                  # noqa: E402
from platoon_harness.config import HarnessConfig                            # noqa: E402

PASS = []
CFG = dataclasses.replace(HarnessConfig(), reasoner_backend="stub", retrieval="rag")   # independent of the shell env
FAKE_KEY = "nvapi-TESTONLY0123456789"
# fingerprints of the code BEFORE v2 (sandbox, 2026-11-30); if the playbook JSON is edited on purpose, re-take them
FP = {"retrieve": "468067b3e72771b5", "records_H0_H1_H3_P": "e2ffbe7c1fe16769", "requests_H1_H3": "6c0cd8cd9c7bb252",
      "trackB": "a025d2bd07e39726"}


def check(name, ok, detail=""):
    PASS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


def h(o):
    return hashlib.sha256(json.dumps(o, sort_keys=True, default=str).encode()).hexdigest()[:16]


def incidents(n_seeds=50):
    for seed in range(n_seeds):
        for sc in EX.scenario_set("all", random.Random(seed), CFG):
            yield seed, sc, EV._ctx_for(sc, CFG)


class FakeOpenAI:
    """Stands in for the `openai` module: records every request, answers with `reply` (str, None = empty, or an
    Exception instance to raise)."""

    def __init__(self, reply='{"fault_category":"NONE","recommended_action":"MAINTAIN","params":{}}'):
        self.reply, self.captured = reply, []
        mod = types.ModuleType("openai")
        outer = self

        class _Comp:
            def create(self, **kw):
                outer.captured.append(kw)
                if isinstance(outer.reply, Exception):
                    raise outer.reply
                msg = types.SimpleNamespace(content=outer.reply, reasoning_content=None)
                return types.SimpleNamespace(choices=[types.SimpleNamespace(message=msg, finish_reason="stop")])
        mod.OpenAI = lambda **kw: types.SimpleNamespace(chat=types.SimpleNamespace(completions=_Comp()))
        self.module = mod

    def __enter__(self):
        self._saved_mod = sys.modules.get("openai")
        self._saved_const = R._nvidia_constants
        self._saved_think = os.environ.pop("PLATOONX_NEMOTRON_THINKING", None)
        sys.modules["openai"] = self.module
        R._nvidia_constants = lambda: ("https://offline.invalid/v1", "nvidia/nemotron-3.5-lightning-30b-a3b", FAKE_KEY)
        return self

    def __exit__(self, *a):
        R._nvidia_constants = self._saved_const
        if self._saved_mod is not None:
            sys.modules["openai"] = self._saved_mod
        else:
            sys.modules.pop("openai", None)
        if self._saved_think is not None:
            os.environ["PLATOONX_NEMOTRON_THINKING"] = self._saved_think
        return False


def test_unchanged():
    got = {}
    got["retrieve"] = h([PB.retrieve(ctx, 3, CFG) for _, _, ctx in incidents(50)])
    recs_all = []
    for seed in range(10):
        recs = []
        res = EV.run_variants(CFG, EX.scenario_set("all", random.Random(seed), CFG), ("H0", "H1", "H3", "P"),
                              records=recs)
        recs_all += [{k: v for k, v in r.items() if k not in ("latency_ms", "fallback_reason")} for r in recs]
        for x in res:
            x.pop("mean_latency_ms", None)
        recs_all.append(res)
    got["records_H0_H1_H3_P"] = h(recs_all)
    with FakeOpenAI() as fk:
        rs = R.LiteLLMReasoner(CFG)
        for sc in EX.scenario_set("all", random.Random(0), CFG):
            ctx = EV._ctx_for(sc, CFG)
            rs.recommend(ctx, playbook=None, history=None)
            rs.recommend(ctx, playbook=PB.retrieve(ctx, k=CFG.rag_top_k, config=CFG), history=[])
        got["requests_H1_H3"] = h([c["messages"] for c in fk.captured])
    saved = KN.KnowledgeRetriever._ensure_kb

    def _no_kb(self):                                     # the fingerprint was taken without a vector store
        self._kb, self._kb_ready = None, False
    KN.KnowledgeRetriever._ensure_kb = _no_kb
    try:
        tb = []
        for seed in range(3):
            r = EV.run_h0_h1_h2(CFG, [EX.perturb(sc, random.Random(seed), CFG) for sc in EX.SCENARIOS])
            for x in r:
                x.pop("mean_latency_ms", None)
            tb.append(r)
        got["trackB"] = h(tb)
    finally:
        KN.KnowledgeRetriever._ensure_kb = saved
    bad = [k for k in FP if got[k] != FP[k]]
    check("1  retrieve(), H0/H1/H3/P records, H1/H3 requests and Track B unchanged", not bad,
          f"({', '.join(f'{k} {got[k]}' for k in FP)}{'; CHANGED: ' + ', '.join(bad) if bad else ''})")


def test_v2_properties():
    p = PB.PlaybookReasoner(CFG)
    n = first_ok = catch_all_bad = nominal_ok = nominal_n = marks_bad = partial_bad = 0
    for _, sc, ctx in incidents(50):
        n += 1
        v2 = PB.retrieve_v2(ctx, 3, CFG)
        top = p.recommend(ctx)
        first_ok += v2[0]["pb_id"] == top.rationale.split()[0] and v2[0]["text"].startswith("#1 FULL MATCH")
        ms = PB.match(ctx)
        if not ctx.extended:
            from platoon_harness.schemas import FAULT_CATEGORIES
            ms = [m for m in ms if m.entry["category"] in FAULT_CATEGORIES]
        fault_full = any(m.full and m.entry["category"] != "NONE" for m in ms)
        cats = {PB.load()["entries"][[e["id"] for e in PB.load()["entries"]].index(x["pb_id"])]["category"] for x in v2}
        catch_all_bad += fault_full and "NONE" in cats
        if sc["truth_fault"] == "NONE":
            nominal_n += 1
            nominal_ok += v2[0]["pb_id"] == "PB-00"
        for x in v2:
            conds = x["text"].split(" conditions: ", 1)[1].split(". Diagnosis:", 1)[0].split("; ")
            marks_bad += any(not (c.endswith(" [met]") or c.endswith(" [NOT met]")) for c in conds)
            if x["full_match"]:
                marks_bad += any(c.endswith("[NOT met]") for c in conds)
            else:
                partial_bad += not ("PARTIAL MATCH" in x["text"] and any(c.endswith("[NOT met]") for c in conds))
    check("2  retrieve_v2: #1 = P's entry, no catch-all next to a fault match, nominal -> PB-00, marks",
          first_ok == n and catch_all_bad == 0 and nominal_ok == nominal_n and marks_bad == 0 and partial_bad == 0,
          f"(#1 right {first_ok}/{n}; catch-all next to a fault {catch_all_bad}; nominal PB-00 first "
          f"{nominal_ok}/{nominal_n}; bad marks {marks_bad}; partial wording errors {partial_bad})")


def test_failure_cases():
    ok, det = True, []
    for seed in range(10):
        scen = {sc["id"]: sc for sc in EX.scenario_set("all", random.Random(seed), CFG)}
        s4 = PB.retrieve_v2(EV._ctx_for(scen["S4_LIFT_FAULT"], CFG), 3, CFG)
        s13 = PB.retrieve_v2(EV._ctx_for(scen["S13_EMV_APPROACH"], CFG), 3, CFG)
        s9 = PB.retrieve_v2(EV._ctx_for(scen["S9_V2V_SPEED_FAULT"], CFG), 3, CFG)
        s4_ok = s4[0]["pb_id"] == "PB-02" and all(x["pb_id"] != "PB-00" for x in s4)
        pb07 = [x for x in s13 if x["pb_id"] == "PB-07"]
        s13_ok = (s13[0]["pb_id"] == "PB-09" and all(x["pb_id"] != "PB-00" for x in s13)
                  and all("PARTIAL MATCH" in x["text"] and "v2v_gap_err_m=" in x["text"]
                          and x["text"].split("v2v_gap_err_m=", 1)[1].split(";")[0].endswith("[NOT met]")
                          for x in pb07))
        s9_ok = s9[0]["pb_id"] == "PB-06" and (len(s9) < 2 or not s9[1]["full_match"]
                                               or "lower priority" in s9[1]["text"])
        ok &= s4_ok and s13_ok and s9_ok
        if not (s4_ok and s13_ok and s9_ok):
            det.append(f"seed {seed}: S4 {s4_ok} S13 {s13_ok} S9 {s9_ok}")
    two_full = sum(len(x) > 1 and x[1]["full_match"] for x in
                   (PB.retrieve_v2(EV._ctx_for(sc, CFG), 3, CFG) for s in range(10)
                    for sc in EX.scenario_set("all", random.Random(s), CFG) if sc["id"] == "S9_V2V_SPEED_FAULT"))
    check("3  Track-B2 failure cases (S4 lift, S13 EMV, S9 speed fault) presented as intended", ok,
          f"(10 seeds; S9 with a second full match {two_full}/10{'; ' + '; '.join(det) if det else ''})")


def test_h4_request():
    with FakeOpenAI() as fk:
        rs = R.LiteLLMReasoner(CFG)
        scen = {sc["id"]: sc for sc in EX.scenario_set("all", random.Random(0), CFG)}
        for sid in ("S4_LIFT_FAULT", "S13_EMV_APPROACH"):
            ctx = EV._ctx_for(scen[sid], CFG)
            rs.recommend(ctx, playbook=PB.retrieve_v2(ctx, k=CFG.rag_top_k, config=CFG),
                         history=list(ctx.recent_faults or []))
    u4 = json.loads(fk.captured[0]["messages"][1]["content"])
    u13 = json.loads(fk.captured[1]["messages"][1]["content"])
    ok4 = (u4["recent_faults"] == ["lift@t"] and u4["playbook"][0].startswith("#1 FULL MATCH")
           and "PB-02" in u4["playbook"][0] and "[fault_category LIFT_FAULT]" in u4["playbook"][0]
           and not any("PB-00" in x for x in u4["playbook"]) and all(len(x) <= CFG.playbook_chars for x in u4["playbook"]))
    ok13 = u13["playbook"][0].startswith("#1 FULL MATCH") and "PB-09" in u13["playbook"][0] and "signals" in u13["incident"]
    sys_core = fk.captured[0]["messages"][0]["content"].endswith(R.SYSTEM_PROMPT)
    sys_ext = fk.captured[1]["messages"][0]["content"].endswith(R.SYSTEM_PROMPT_EXT)
    check("4  H4 request: incident's recent faults, #1 entry within budget, prompts unchanged",
          ok4 and ok13 and sys_core and sys_ext,
          f"(S4 {ok4}, S13 {ok13}, core prompt {sys_core}, extended prompt {sys_ext})")


def test_fallback_reasons():
    ctx = EV._ctx_for(EX.scenario_set("all", random.Random(0), CFG)[0], CFG)
    out = {}
    for name, reply in (("ok", '{"fault_category":"NONE","recommended_action":"MAINTAIN","params":{}}'),
                        ("empty", None), ("nojson", "I think the link is fine."),
                        ("exc", RuntimeError(f"401 Incorrect API key {FAKE_KEY} for nvapi-OTHERKEY987654 at url"))):
        with FakeOpenAI(reply):
            rs = R.LiteLLMReasoner(CFG)
            rec = rs.recommend(ctx)
            out[name] = (rec.source, rs.last_error)
    ok = (out["ok"] == ("litellm", "") and out["empty"][0] == "stub" and out["empty"][1].startswith("empty content")
          and out["nojson"][0] == "stub" and out["nojson"][1].startswith("no usable JSON")
          and out["exc"][0] == "stub" and out["exc"][1].startswith("RuntimeError")
          and FAKE_KEY not in out["exc"][1] and "OTHERKEY987654" not in out["exc"][1])
    check("5  fallback reasons recorded, key redacted", ok,
          f"(empty: {out['empty'][1]!r}; exception: {out['exc'][1]!r})")


def test_records():
    cfg = dataclasses.replace(CFG, reasoner_backend="litellm")
    recs = []
    with FakeOpenAI(None):                                     # every model call returns empty content
        EV.run_variants(cfg, EX.scenario_set("all", random.Random(0), CFG)[:4], ("H0", "H3", "H4", "P"), records=recs)
    model = [r for r in recs if r["variant"] in ("H3", "H4")]
    det = [r for r in recs if r["variant"] in ("H0", "P")]
    ok = (all(r["source"] == "stub" and r["fallback_reason"].startswith("empty content") for r in model)
          and all(r["fallback_reason"] == "" for r in det) and len(model) == 8)
    check("6  run_variants records carry fallback_reason", ok, f"({len(recs)} records)")


def test_seed_start():
    tmp = tempfile.mkdtemp(prefix="pbv2_")
    try:
        EX.run2(n_seeds=1, which="all", variants=("H0", "H4", "P"), tag="t", config=CFG, out_dir=tmp, seed_start=10)
        with open(os.path.join(tmp, "trackB2_t_per_scenario.csv"), newline="", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        md = open(os.path.join(tmp, "trackB2_t_summary.md"), encoding="utf-8").read()
        ok = (rows and all(r["seed"] == "10" for r in rows) and "fallback_reason" in rows[0]
              and "from seed 10" in md and "H4 model + playbook v2" in md and len(rows) == 3 * 18)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    check("7  run2(seed_start=10): seeds 10.., new column, H4 in the summary (temporary folder)", ok,
          f"({len(rows)} rows)")


def test_runtime_retrieval():
    ctx = EV._ctx_for(EX.scenario_set("all", random.Random(0), CFG)[3], CFG)        # S4
    v1 = KN.KnowledgeRetriever(dataclasses.replace(CFG, retrieval="playbook")).retrieve_playbook("NORMAL", ctx=ctx)
    v2 = KN.KnowledgeRetriever(dataclasses.replace(CFG, retrieval="playbook_v2")).retrieve_playbook("NORMAL", ctx=ctx)
    ok = v1 == PB.retrieve(ctx, 3, CFG) and v2 == PB.retrieve_v2(ctx, 3, CFG) and v1 != v2
    check("8  runtime retrieval: 'playbook' = retrieve(), 'playbook_v2' = retrieve_v2()", ok)


def test_guard_no_openai():
    cfg = dataclasses.replace(CFG, reasoner_backend="litellm")
    tmp = tempfile.mkdtemp(prefix="pbv2_")
    saved = sys.modules.get("openai")
    sys.modules["openai"] = None                               # 'import openai' now fails, as in conda base
    try:
        res = EX.run2(n_seeds=2, which="all", variants=("H3", "H4", "P"), tag="g", config=cfg, out_dir=tmp)
        written = os.listdir(tmp)
    finally:
        if saved is not None:
            sys.modules["openai"] = saved
        else:
            sys.modules.pop("openai", None)
        shutil.rmtree(tmp, ignore_errors=True)
    ok = bool(res.get("stopped")) and "openai" in res["stopped"] and not written
    check("9  no 'openai' in this python -> stop before writing any file", ok, f"({res.get('stopped', '')[:70]}...)")


def test_guard_all_fail():
    cfg = dataclasses.replace(CFG, reasoner_backend="litellm")
    tmp = tempfile.mkdtemp(prefix="pbv2_")
    try:
        with FakeOpenAI(None):                                 # the model is reachable but answers nothing usable
            res = EX.run2(n_seeds=3, which="all", variants=("H3", "P"), tag="g", config=cfg, out_dir=tmp)
        with open(os.path.join(tmp, "trackB2_g_per_scenario.csv"), newline="", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    ok = res.get("seeds_done") == 1 and len(rows) == 2 * 18 and all(r["seed"] == "0" for r in rows)
    check("10 every model call fails -> stop after the first seed", ok,
          f"(seeds done {res.get('seeds_done')}, {len(rows)} rows)")


def main():
    test_unchanged()
    test_v2_properties()
    test_failure_cases()
    test_h4_request()
    test_fallback_reasons()
    test_records()
    test_seed_start()
    test_runtime_retrieval()
    test_guard_no_openai()
    test_guard_all_fail()
    print(f"\n{sum(PASS)}/{len(PASS)} PASS")
    return 0 if all(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
