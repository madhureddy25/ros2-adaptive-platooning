"""Targeted recovery playbook keyed to fault signatures (item 5, 2026-11-30).

Why: Track B (40 seeds, Nemotron) found that the generic RAG corpus made the advisory model WORSE
(diagnostic accuracy 0.59 with RAG vs 0.66 without). Two reasons, both visible in the code:
  * the retrieval query depends only on the comms mode ("recovery procedure for NORMAL / DEGRADED / BLACKOUT
    communication condition in platooning"), so a lift fault and a nominal run get the same chunks;
  * the chunks are generic engineering text, not this project's recovery rules or results.
The playbook replaces that context with ~16 curated entries (recovery_playbook.json). Each entry is keyed to a
SIGNATURE - conditions on measurable signals (information age, range-sensor vs V2V disagreement, predecessor
tracking, heartbeats, ...) - and carries the diagnosis, the recommended action from the harness vocabulary, what the
vehicle-level layer already does on its own, contraindications, and the project evidence behind it.

Three uses, all ADVISORY (the deterministic M4/M5 supervisors and the vehicle-level fallback keep authority):
  match(ctx)            ranked entries for an incident (full matches by priority tier first)
  retrieve(ctx, k)      compact entries for the model prompt (harness retrieval='playbook', variant H3)
  retrieve_v2(ctx, k)   the same entries with three presentation fixes from the Track-B2 Nemotron run (variant H4,
                        retrieval='playbook_v2'): no nominal catch-all next to a fault match, conditions marked
                        [met] / [NOT met], rank wording (#1 = the playbook diagnosis). retrieve() is unchanged.
  PlaybookReasoner      deterministic: the top full match becomes the recommendation (variant P)
  LiveAdvisor           print-only advisories during a simulation (chrono_six_adaptive --watch)
  python -m platoon_harness.playbook --markdown   regenerates PLATOON-X_Recovery_Playbook.md from the JSON
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence

from .config import HarnessConfig, DEFAULT_CONFIG
from .schemas import IncidentContext, RecoveryRecommendation

HERE = os.path.dirname(os.path.abspath(__file__))
PLAYBOOK_FILE = os.path.join(HERE, "recovery_playbook.json")
_CACHE: Dict[str, Any] = {}


def load(path: Optional[str] = None) -> Dict[str, Any]:
    p = path or PLAYBOOK_FILE
    if p not in _CACHE:
        with open(p, encoding="utf-8") as fh:
            _CACHE[p] = json.load(fh)
    return _CACHE[p]


# ----------------------------------------------------------------------------- signals
def features(ctx: IncidentContext, states: Optional[Sequence[Any]] = None) -> Dict[str, float]:
    """Signals of an incident: the core context fields plus any extended signals the caller measured."""
    f: Dict[str, float] = {
        "aoi_s": float(ctx.comm.aoi_s), "loss": float(ctx.comm.loss), "delay_ms": float(ctx.comm.delay_ms),
        "jitter_ms": float(ctx.comm.jitter_ms), "min_gap_m": float(ctx.min_gap_m),
        "spacing_error_m": float(ctx.spacing_error_m),
    }
    lifted = any("lift" in str(r).lower() for r in (ctx.recent_faults or []))
    if states is not None:
        lifted = lifted or any(getattr(s, "is_lifted", False) for s in states)
    f["lift_flag"] = 1.0 if lifted else 0.0
    for k, v in (getattr(ctx, "signals", None) or {}).items():
        if v is not None:
            f[k] = float(v)
    return f


def _cond(c: Dict[str, Any], f: Dict[str, float]) -> bool:
    if "any" in c:
        return any(_cond(x, f) for x in c["any"])
    v = f.get(c["signal"])
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return bool(c.get("if_absent", False))
    thr = float(c["value"])
    if "rel" in c:
        base = f.get(c.get("rel_of", ""))
        if base is not None:
            thr += float(c["rel"]) * abs(base)
    op = c["op"]
    if op == ">":
        return v > thr
    if op == ">=":
        return v >= thr
    if op == "<":
        return v < thr
    if op == "<=":
        return v <= thr
    if op == "==":
        return abs(v - thr) < 1e-9
    if op == "!=":
        return abs(v - thr) >= 1e-9
    if op == "abs>":
        return abs(v) > thr
    if op == "abs<=":
        return abs(v) <= thr
    raise ValueError(f"unknown op {op!r}")


def _cond_text(c: Dict[str, Any], f: Dict[str, float]) -> str:
    if "any" in c:
        return "(" + " or ".join(_cond_text(x, f) for x in c["any"]) + ")"
    v = f.get(c["signal"])
    rel = f" + {c['rel']:g}*{c['rel_of']}" if "rel" in c else ""
    vs = "n/a" if v is None else f"{v:.3g}"
    return f"{c['signal']}={vs} {c['op']} {c['value']:g}{rel}"


@dataclass
class Match:
    entry: Dict[str, Any]
    satisfied: int
    total: int
    detail: List[str] = field(default_factory=list)

    @property
    def full(self) -> bool:
        return self.satisfied == self.total

    @property
    def score(self) -> float:
        return self.satisfied / max(1, self.total)


def match(ctx: IncidentContext, states: Optional[Sequence[Any]] = None,
          pb: Optional[Dict[str, Any]] = None, feats: Optional[Dict[str, float]] = None) -> List[Match]:
    """All entries ranked: full matches first (priority tier, then the most specific signature, then file
    order), then partial matches by the share of conditions met."""
    pb = pb or load()
    f = feats if feats is not None else features(ctx, states)
    out = []
    for i, e in enumerate(pb["entries"]):
        sig = e["signature"]
        ok = [_cond(c, f) for c in sig]
        out.append((i, Match(e, sum(ok), len(sig), [("OK " if o else "no ") + _cond_text(c, f)
                                                     for c, o in zip(sig, ok)])))
    full = sorted([(m.entry["tier"], -m.total, i, m) for i, m in out if m.full], key=lambda z: z[:3])
    part = sorted([(-m.score, m.entry["tier"], i, m) for i, m in out if not m.full], key=lambda z: z[:3])
    return [z[-1] for z in full] + [z[-1] for z in part]


def law_headway(aoi_s: float, config: HarnessConfig = DEFAULT_CONFIG) -> float:
    """The CHRONO-6 law's target gap: 0.5 + KGAIN (age - 0.10), clamped to the envelope (KGAIN frozen at 7)."""
    h = 0.5 + config.kgain_frozen * max(0.0, aoi_s - config.aoi_degraded_s)
    return round(max(config.headway_min_s, min(config.headway_max_s, h)), 3)


def recommendation(entry: Dict[str, Any], ctx: IncidentContext, config: HarnessConfig = DEFAULT_CONFIG,
                   detail: Optional[List[str]] = None, source: str = "playbook") -> RecoveryRecommendation:
    params = dict(entry.get("params") or {})
    if params.get("target_headway_s") == "law":
        params["target_headway_s"] = law_headway(ctx.comm.aoi_s, config)
    return RecoveryRecommendation(
        fault_category=entry["category"], recommended_action=entry["action"], params=params,
        rationale=f"{entry['id']} {entry['name']}: {entry['diagnosis']}",
        evidence=[f"{entry['id']} signature: " + "; ".join(d[3:] for d in (detail or []) if d.startswith("OK"))]
        + list(entry.get("evidence") or [])[:1],
        source=source)


class PlaybookReasoner:
    """Deterministic playbook baseline (variant P): the top full match is the recommendation."""
    source = "playbook"

    def __init__(self, config: HarnessConfig = DEFAULT_CONFIG, pb: Optional[Dict[str, Any]] = None):
        self._cfg = config
        self._pb = pb

    def recommend(self, ctx: IncidentContext, playbook=None, history=None) -> RecoveryRecommendation:
        ms = match(ctx, pb=self._pb)
        top = next((m for m in ms if m.full), None)
        if top is None:                                  # cannot happen with PB-00 present; be safe anyway
            return RecoveryRecommendation("UNKNOWN", "MAINTAIN", {}, "no playbook signature matched", [],
                                          self.source)
        return recommendation(top.entry, ctx, self._cfg, top.detail, self.source)


# ----------------------------------------------------------------------------- prompt context (H3)
def entry_text(m: Match, ctx: Optional[IncidentContext] = None, config: HarnessConfig = DEFAULT_CONFIG) -> str:
    e = m.entry
    params = dict(e.get("params") or {})
    if params.get("target_headway_s") == "law" and ctx is not None:
        params["target_headway_s"] = law_headway(ctx.comm.aoi_s, config)
    act = e["action"] + (f" {params}" if params else "")
    alt = f"; also acceptable: {', '.join(e['also_allowed'])}" if e.get("also_allowed") else ""
    sig = "; ".join(d[3:] for d in m.detail)
    return (f"{e['id']} {e['name']} [fault_category {e['category']}] signature {m.satisfied}/{m.total} met ({sig}). "
            f"Diagnosis: {e['diagnosis']} Recommended: {act}{alt}. Vehicle layer: {e['vehicle_layer']} "
            f"Do not: {' '.join(e.get('do_not') or [])} Evidence: {(e.get('evidence') or [''])[0]}")


def retrieve(ctx: IncidentContext, k: int = 3, config: HarnessConfig = DEFAULT_CONFIG,
             states: Optional[Sequence[Any]] = None) -> List[Dict[str, Any]]:
    """Top-k entries for the model prompt: the full matches by priority, then the closest partial matches. For a
    context without the extended vocabulary only entries with a core fault category are offered."""
    ms = match(ctx, states)
    if not getattr(ctx, "extended", False):
        from .schemas import FAULT_CATEGORIES
        ms = [m for m in ms if m.entry["category"] in FAULT_CATEGORIES]
    return [{"pb_id": m.entry["id"], "full_match": m.full, "score": round(m.score, 3),
             "text": entry_text(m, ctx, config)} for m in ms[:k]]


# ----------------------------------------------------------------------------- prompt context v2 (H4)
# Added after the Track-B2 Nemotron run (harness_logs/trackB2_nemotron_v1_*). retrieve() / entry_text() above stay
# byte-identical, so H3 and the runtime retrieval='playbook' reproduce exactly. Three presentation faults were found
# by rebuilding the exact H3 prompts offline:
#   1. the nominal catch-all PB-00 ('Fresh information, no fault signature', signature aoi_s < 0.1) is offered as
#      'signature 1/1 met' next to a fault entry whenever the link is fresh - S4 lift fault: PB-02 + PB-00 both
#      '1/1 met', the model answered NONE in 8/10 (H1, without the playbook, found the lift in 8/8);
#   2. conditions are listed without saying which one failed, so a partial match reads like a match - S13 seed 5:
#      PB-07 '3/4 met' was chosen although its gap condition is false (v2v_gap_err 0.43 m, threshold 2.21 m);
#   3. nothing says which full match is the diagnosis when two are true - S9: V2V speed fault + aged link (aoi 0.10-
#      0.13 s), the model reported DEGRADED_LINK in 2/8 answers.
def _cond_mark(d: str) -> str:
    """'OK aoi_s=0.04 < 0.1' -> 'aoi_s=0.04 < 0.1 [met]';  'no ...' -> '... [NOT met]'."""
    return d[3:] + (" [met]" if d.startswith("OK") else " [NOT met]")


def entry_text_v2(m: Match, rank: int, ctx: Optional[IncidentContext] = None,
                  config: HarnessConfig = DEFAULT_CONFIG) -> str:
    e = m.entry
    params = dict(e.get("params") or {})
    if params.get("target_headway_s") == "law" and ctx is not None:
        params["target_headway_s"] = law_headway(ctx.comm.aoi_s, config)
    act = e["action"] + (f" {params}" if params else "")
    alt = f"; also acceptable: {', '.join(e['also_allowed'])}" if e.get("also_allowed") else ""
    if m.full and rank == 1:
        head = "#1 FULL MATCH, highest priority = the playbook diagnosis (report this fault_category)"
    elif m.full:
        head = f"#{rank} FULL MATCH, lower priority (also true; #1 is the diagnosis)"
    else:
        head = f"#{rank} PARTIAL MATCH {m.satisfied}/{m.total} (a condition is NOT met; not a diagnosis)"
    body = (f"{e['id']} {e['name']} [fault_category {e['category']}] conditions: "
            f"{'; '.join(_cond_mark(d) for d in m.detail)}. Diagnosis: {e['diagnosis']} Recommended: {act}{alt}. "
            f"Vehicle layer: {e['vehicle_layer']}")
    if m.full:
        body += f" Do not: {' '.join(e.get('do_not') or [])} Evidence: {(e.get('evidence') or [''])[0]}"
    return f"{head}: {body}"


def retrieve_v2(ctx: IncidentContext, k: int = 3, config: HarnessConfig = DEFAULT_CONFIG,
                states: Optional[Sequence[Any]] = None) -> List[Dict[str, Any]]:
    """Top-k entries for the model prompt (variant H4): the ranking of retrieve() (so #1 is always the entry the
    deterministic variant P recommends), without the nominal catch-all when a fault entry fully matches, with every
    condition marked [met] / [NOT met] and the rank stated."""
    ms = match(ctx, states)
    if not getattr(ctx, "extended", False):
        from .schemas import FAULT_CATEGORIES
        ms = [m for m in ms if m.entry["category"] in FAULT_CATEGORIES]
    if any(m.full and m.entry["category"] != "NONE" for m in ms):
        ms = [m for m in ms if m.entry["category"] != "NONE"]      # 'no fault signature' is false here
    return [{"pb_id": m.entry["id"], "full_match": m.full, "score": round(m.score, 3), "rank": r,
             "text": entry_text_v2(m, r, ctx, config)} for r, m in enumerate(ms[:k], 1)]


# ----------------------------------------------------------------------------- live advisories (print-only)
class LiveAdvisor:
    """Print-only advisories for a running simulation. Feed it signals (same keys as the playbook) for one
    follower now and then; it prints when that follower's advice (fault category + action of the top full match)
    changes and the new advice has held for `hold` s (no flicker between neighbouring entries with the same advice).
    It never returns anything that feeds back into control."""

    def __init__(self, name: str = "", hold: float = 0.3, printer=print, config: HarnessConfig = DEFAULT_CONFIG):
        self.name, self.hold, self._print, self._cfg = name, hold, printer, config
        self._cur: Dict[Any, str] = {}
        self._cand: Dict[Any, Any] = {}
        self.log: List[Dict[str, Any]] = []

    def update(self, t: float, who: Any, signals: Dict[str, Optional[float]]) -> None:
        from .schemas import CommMetrics
        aoi = float(signals.get("aoi_s") or 0.0)
        ctx = IncidentContext(t=t, mode=self._cfg.mode_from_aoi(aoi), comm=CommMetrics(
            delay_ms=float(signals.get("delay_ms") or 0.0), loss=float(signals.get("loss") or 0.0), aoi_s=aoi),
            spacing_error_m=float(signals.get("spacing_error_m") or 0.0),
            min_gap_m=float(signals.get("min_gap_m") if signals.get("min_gap_m") is not None else 1e9),
            active_controller=str(signals.get("controller", "")), recent_faults=[],
            signals={k: v for k, v in signals.items() if isinstance(v, (int, float)) and v is not None},
            extended=True)
        top = next((m for m in match(ctx) if m.full), None)
        if top is None:
            return
        pid = top.entry["id"]
        key = (top.entry["category"], top.entry["action"])
        if self._cur.get(who) == key:
            self._cand.pop(who, None)
            return
        c = self._cand.get(who)
        if c is None or c[0] != key:
            self._cand[who] = (key, t)
            return
        if t - c[1] < self.hold:
            return
        first = who not in self._cur
        self._cur[who] = key
        self._cand.pop(who, None)
        if pid == "PB-00" and first:
            return                                       # do not announce "nominal" at start-up
        rec = recommendation(top.entry, ctx, self._cfg, top.detail)
        self.log.append(dict(t=round(t, 2), who=who, entry=pid, action=rec.recommended_action, params=rec.params))
        e = top.entry
        self._print(f"  [playbook] t={t:6.2f} s {self.name}{who}: {pid} {e['name']} -> {rec.recommended_action}"
                    + (f" {rec.params}" if rec.params else "")
                    + f"\n             why: " + "; ".join(d[3:] for d in top.detail)
                    + f"\n             vehicle layer: {e['vehicle_layer']}"
                    + f"\n             evidence: {(e.get('evidence') or [''])[0]}")


# ----------------------------------------------------------------------------- documentation
def _results_section() -> List[str]:
    """Track-B2 result with Nemotron (harness_logs/trackB2_nemotron_v1_*), analysed 2026-11-30. Static text: the
    numbers are from that run and from rebuilding its exact H3 prompts offline (test_playbook_v2.py)."""
    return [
        "## Track-B2 result — Nemotron 3.5 Lightning, 10 seeds × 18 incidents (2026-11-30)", "",
        "Files: `harness_logs/trackB2_nemotron_v1_summary.md` / `_per_scenario.csv` "
        "(`--set all --variants H0,H1,H3,P --seeds 10`).", "",
        "| | H1 model | H3 model + playbook | P playbook rules |", "|---|---|---|---|",
        "| Diagnostic accuracy (mean ± 95 % CI over seeds) | 0.584 ± 0.052 | 0.855 ± 0.033 | 1.000 |",
        "| Action in the allowed set | 0.561 ± 0.057 | 0.905 ± 0.033 | 1.000 |",
        "| Valid but outside the allowed set | 0.433 ± 0.058 | 0.095 ± 0.033 | 0.000 |",
        "| Invalid output | 0.006 ± 0.011 | 0.000 | 0.000 |",
        "| Answered by the model (the rest fell back to the stub) | 132 / 180 | 154 / 180 | — |",
        "| Accuracy of the model's own answers | 83 / 132 = 0.629 | 142 / 154 = 0.922 | — |",
        "| Median latency of the model's answers | 24.8 s | 25.2 s | 0.2 ms (mean) |", "",
        "The playbook raised the model's diagnostic accuracy from 0.58 to 0.86 (0.63 to 0.92 counting only the "
        "answers the model gave itself). The summary's mean latencies (42.9 s vs 27.8 s) differ because of a few "
        "very slow failed H1 calls; the model's own answers take the same time with and without the playbook.", "",
        "**Where it helped** (model's own answers, H1 → H3): S12 leader loss 0/8 → 9/9, S5 sub-floor gap 0/9 → 5/5, "
        "S14 string amplification 2/6 → 9/9, S15 range-sensor fault 2/5 → 8/8, S10 predecessor not tracking 3/7 → 8/8, "
        "S17 jitter 1/4 → 10/10, S1 nominal 5/9 → 10/10, S8 GPS position fault 4/5 → 10/10, S9 V2V speed fault "
        "2/7 → 6/8, S13 emergency vehicle 0/8 → 2/4. **Where it hurt:** S4 lift fault, 8/8 → 2/10.", "",
        "**Error budget of H3 (26 wrong of 180):** 14 are stub fallbacks (the stub knows the comms modes only), 12 are "
        "the model's: S4 lift fault 8 (answered NONE), S9 V2V speed fault 2 (DEGRADED_LINK), S13 emergency vehicle 2 "
        "(NONE once, V2V_DATA_FAULT once).", "",
        "### Why S4 (lift fault) failed: the nominal catch-all was offered as a match", "",
        "Rebuilding the exact H3 prompt: PB-02 *Lift fault* and PB-00 *Nominal* are both listed as 'signature 1/1 met', "
        "and PB-00's diagnosis reads 'Fresh information, no fault signature'. PB-00's signature is only aoi_s < 0.1, so "
        "it is true whenever the link is fresh — including during a lift fault. S4 is a core incident: no 'signals' "
        "block, the core system prompt asks to ground the advice in the comms telemetry, and the lift shows only as "
        "'lift@t' in the incident's recent faults while the prompt's top-level recent_faults (the history) is an empty "
        "list (in H1 too). In 8 of 10 seeds the model answered NONE / MAINTAIN, its rationale citing aoi_s < 0.1 (once literally "
        "'PB-00 NONE signature met'). Without the playbook (H1) it found the lift in 8 of 8 answers. Across all H3 "
        "answers, accuracy was 41/51 = 0.80 when PB-00 was offered next to a fully matching fault entry and "
        "101/103 = 0.98 otherwise.", "",
        "Safety was not affected: the advice is advisory, and the deterministic supervisor applied EMERGENCY_STOP in "
        "S4 in all 40 records (every variant, every seed).", "",
        "### Why S13 (emergency vehicle) failed: fallbacks, and a partial match that read like a match", "",
        "6 of the 10 H3 incidents fell back to the stub (which answers NONE). Of the 4 model answers, 2 were right, 1 "
        "was NONE (PB-00 offered again) and 1 was V2V_DATA_FAULT: it chose PB-07, listed as 'signature 3/4 met' "
        "without saying which condition failed (its gap condition was false: v2v_gap_err 0.43 m against a 2.21 m "
        "threshold). The recommended action was MAINTAIN in 9 of the 10 H3 records (fallbacks included), which is "
        "right — the deterministic "
        "yield FSM does the work — so S13 is a labelling miss, not an action miss. Without the playbook (H1) the model "
        "never labelled the ambulance (0/8): it does not treat EMV preemption as a fault category on its own.", "",
        "### S9 (V2V speed fault): two true entries", "",
        "In 8 of 10 seeds the perturbed information age (0.10-0.13 s) also matches PB-12 *Degraded link*, so two "
        "entries fully match; the label is the higher-priority PB-06. The model picked PB-12 in 2 of 8 answers.", "",
        "### Stub fallbacks", "",
        "26 of 180 H3 calls (14 %) and 48 of 180 H1 calls (27 %) fell back to the stub; the v1 run did not record why. "
        "Under H3 they cluster in S13 (6/10) and S5 (5/10). If failures were independent at 14 %, some scenario would "
        "reach 6/10 in about 2 % of runs, so a prompt-dependent cause is likely but not proven. The harness now records "
        "the reason per incident (`fallback_reason` column; the API key is redacted).", "",
        "### Playbook v2 (variant H4) — presentation only; entries, signatures, P and H3 unchanged", "",
        "1. The nominal catch-all (category NONE) is offered only when no fault entry fully matches.",
        "2. Every condition is marked [met] / [NOT met]; partial matches say 'a condition is NOT met; not a diagnosis'.",
        "3. Each entry states its rank: #1 is the playbook diagnosis (always the entry P recommends); lower full "
        "matches are 'also true, lower priority'.",
        "4. H4 passes the incident's own recent faults as the history (no empty top-level list next to 'lift@t').", "",
        "Offline check (`python test_playbook_v2.py`, 10/10): retrieve(), the H0/H1/H3/P records, the exact H1/H3 model "
        "requests and the Track-B results reproduce the fingerprints taken before v2; on 50 seeds × 18 incidents the "
        "v2 #1 entry equals P's in 900/900 and the catch-all never sits next to a fault match. With "
        "HARNESS_REASONER=litellm the driver now stops before writing anything if this python cannot call the model "
        "(a first v2 attempt ran in conda base without the `openai` package: all 360 model calls went to the stub, "
        "so its files are not a result), and after the first seed if no model call succeeded.", "",
        "**How v2 must be judged.** v2 was designed after looking at seeds 0-9, so it is evaluated on fresh "
        "perturbation seeds (10-19) against H3 on the same seeds: `--variants H3,H4,P --seeds 10 --seed-start 10 "
        "--tag nemotron_v2`. Gains on S4, S13 and S9 are expected by construction and are not independent evidence; the "
        "informative checks are that the other 15 scenarios do not get worse and what the fallback reasons are. The "
        "v1 numbers above remain the result of the pre-defined protocol.", "",
        "### v2 result on fresh seeds 10-19 (2026-11-30)", "",
        "Files: `harness_logs/trackB2_nemotron_v2_*` (seeds 10-19) and `harness_logs/trackB2_nemotron_v2_s16_*` "
        "(seed 16 re-run: the first run of that seed lost its internet connection, 30 APIConnectionError fallbacks, "
        "so it is replaced). 18 incidents x 10 seeds per variant.", "",
        "| | H3 model + playbook | H4 model + playbook v2 | P playbook rules |", "|---|---|---|---|",
        "| Diagnostic accuracy (mean ± 95 % CI over seeds) | 0.822 ± 0.062 | 0.989 ± 0.017 | 1.000 |",
        "| Action in the allowed set | 0.872 ± 0.042 | 0.989 ± 0.017 | 1.000 |",
        "| Correct, pooled | 148 / 180 | 178 / 180 | 180 / 180 |",
        "| Answered by the model (the rest fell back to the stub) | 142 / 180 | 176 / 180 | — |",
        "| Accuracy of the model's own answers | 135 / 142 = 0.951 | 176 / 176 = 1.000 | — |",
        "| Fallbacks: output cut at the token limit | 38 | 4 | — |",
        "| Median latency of the model's answers | 25.5 s | 19.4 s | about 1 ms |", "",
        "* **Paired per seed (H4 - H3): +0.167 ± 0.068** (95 % CI, t with 9 degrees of freedom); H4 is better in 9 of "
        "10 seeds and equal in one (seed 16), never worse.",
        "* **No scenario got worse:** H4 >= H3 in all 18 scenarios. H4 is correct in every incident except two lift-"
        "fault incidents (S4 0.8), and both of those are fallbacks to the stub, not model answers. H3 -> H4 on the "
        "targeted scenarios: S4 lift fault 0.4 -> 0.8, S9 V2V speed fault 0.2 -> 1.0, S13 emergency vehicle "
        "0.3 -> 1.0. H3's own errors repeat the v1 pattern (S4: NONE three times citing the nominal entry, "
        "DEGRADED_LINK once).",
        "* **Why the fallbacks clustered in v1:** the fallback reason is now logged. Under H3, 38 calls ended with "
        "the model's visible reasoning ('Here's a thinking process: ...') filling the 4096-token budget before the "
        "JSON (finish_reason=length), in the same scenarios that clustered in v1 (S9, S13, S5, S18). With the v2 "
        "presentation this happened 4 times.",
        "* **Reading it honestly:** seeds 10-19 are fresh, the 18 scenario definitions are not. The deterministic "
        "playbook P scores 1.000 on the same incidents and v2's #1 entry is P's diagnosis, so on this scenario set the "
        "model with the v2 playbook matches the deterministic rules but does not exceed them; what it adds is the "
        "written explanation, at about 20 s per answer, and it stays advisory.", ""]


def render_markdown(pb: Optional[Dict[str, Any]] = None) -> str:
    pb = pb or load()
    L = [f"# {pb['name']} — fault signatures → recovery", "",
         f"Version {pb['version']}. Generated from `platoon_harness/recovery_playbook.json` by "
         "`python -m platoon_harness.playbook --markdown` (edit the JSON, not this file).", "",
         pb["purpose"], "",
         "## Why a targeted playbook", "",
         "Track B (40 seeds, Nemotron 3.5 Lightning) measured the advisory model with and without the generic RAG "
         "corpus: diagnostic accuracy 0.66 without it, 0.59 with it. The code shows why the corpus could not help: "
         "the retrieval query is `recovery procedure for <mode> communication condition in platooning`, so it depends "
         "on the comms mode only. Over the 18 Track-B2 incidents (11 different fault categories) it produces 3 distinct "
         "queries — a lift fault, an approaching ambulance, a lost leader and a nominal run all receive the same "
         "chunks — and the chunks are generic engineering text, not this project's recovery rules or results.", "",
         "The playbook is keyed to the fault instead: each entry has a signature (conditions on measured signals), "
         "and the entries whose signatures match the incident are what the model receives.", "",
         "## How it is used (all advisory; the deterministic supervisors and the vehicle-level fallback decide)", "",
         "* **Model context (Track-B2 variant H3):** the top 3 matched entries go into the prompt instead of RAG "
         "chunks (`HARNESS_RETRIEVAL=playbook` for the runtime).",
         "* **Model context v2 (variant H4, added after the Nemotron run below):** the same entries without the "
         "nominal catch-all next to a fault match, with every condition marked [met] / [NOT met] and the rank stated "
         "(`HARNESS_RETRIEVAL=playbook_v2` for the runtime). H3 is kept unchanged so its result reproduces.",
         "* **Deterministic baseline (variant P):** the top full match is the recommendation (`PlaybookReasoner`).",
         "* **Live advisories:** `chrono_six_adaptive.py --watch` (or `PLATOONX_PLAYBOOK=1`) prints the matched entry "
         "for each follower when its advice changes; print-only, it never feeds control.", "",
         "## How it is evaluated (Track B2, `python -m platoon_harness.experiment --set all ...`)", "",
         "18 incidents per seed: the original five Track-B scenarios (labels from the deterministic policy, as before) "
         "and 13 extended ones with an injected fault (slow link, bursty loss, GPS position fault, V2V speed fault, "
         "predecessor not tracking, blackout while closing, leader loss, emergency vehicle, string amplification, "
         "range-sensor fault, blind follower, jitter, nominal with all signals), perturbed per seed inside each "
         "fault's regime. Variants: H0 rules only, H1 model, H2 model + generic RAG, H3 model + playbook, P playbook "
         "rules. Metrics: diagnostic accuracy, action in the scenario's allowed set, validity, adjudication, latency; "
         "per-scenario accuracy shows where the context helps. Caveat: the labels and the playbook encode the same "
         "project policy, so P's score is a coverage / robustness check, not independent validation; the question "
         "the experiment answers is whether the targeted context helps the MODEL (H3 vs H1 and H2).", ""]
    L += _results_section()
    L += ["## Signals", "", "| signal | meaning |", "|---|---|"]
    L += [f"| `{k}` | {v} |" for k, v in pb["signals"].items()]
    L += ["", "## Entries (checked in this order: priority tier, then the most specific signature)", "",
          "| id | tier | signature | fault category | action |", "|---|---|---|---|---|"]

    def ct(c):
        if "any" in c:
            return "(" + " or ".join(ct(x) for x in c["any"]) + ")"
        rel = f" + {c['rel']:g}·{c['rel_of']}" if "rel" in c else ""
        ab = " (or unknown)" if c.get("if_absent") else ""
        return f"`{c['signal']}` {c['op']} {c['value']:g}{rel}{ab}"

    order = sorted(enumerate(pb["entries"]), key=lambda z: (z[1]["tier"], -len(z[1]["signature"]), z[0]))
    for _, e in order:
        L.append(f"| {e['id']} | {e['tier']} | {' and '.join(ct(c) for c in e['signature'])} | {e['category']} | "
                 f"{e['action']}{(' / ' + ', '.join(e['also_allowed'])) if e.get('also_allowed') else ''} |")
    for _, e in order:
        L += ["", f"### {e['id']} — {e['name']}", "",
              f"* **Signature:** {' and '.join(ct(c) for c in e['signature'])}",
              f"* **Diagnosis:** {e['diagnosis']}",
              f"* **Recommended action:** `{e['action']}`" + (f" {e['params']}" if e.get('params') else "")
              + (f"; also acceptable: {', '.join('`' + a + '`' for a in e['also_allowed'])}" if e.get('also_allowed') else ""),
              f"* **What the vehicle layer already does:** {e['vehicle_layer']}",
              f"* **Do not:** {' '.join(e.get('do_not') or [])}"]
        L += [f"* **Evidence:** {ev}" for ev in e.get("evidence") or []]
    return "\n".join(L) + "\n"


def main(argv=None) -> int:
    import argparse
    ap = argparse.ArgumentParser(description="recovery playbook tools")
    ap.add_argument("--markdown", action="store_true", help="write PLATOON-X_Recovery_Playbook.md")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    if a.markdown:
        out = a.out or os.path.join(os.path.dirname(HERE), "PLATOON-X_Recovery_Playbook.md")
        with open(out, "w", encoding="utf-8") as fh:
            fh.write(render_markdown())
        print(f"wrote {out}")
    else:
        for e in load()["entries"]:
            print(f"{e['id']:6s} tier {e['tier']}  {e['category']:24s} {e['action']:24s} {e['name']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
