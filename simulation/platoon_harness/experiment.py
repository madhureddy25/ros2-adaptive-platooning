"""v0.5 — Track-B Monte-Carlo experiment driver (H0 / H1 / H2 across seeds).

Runs the harness evaluation over many seeded, perturbed copies of the fixed scenario
set and writes paper-ready outputs:
    harness_logs/trackB_per_seed.csv   (one row per seed x variant)
    harness_logs/trackB_summary.csv    (mean / std / 95% CI per variant x metric)
    harness_logs/trackB_summary.md     (a Markdown table to paste into the thesis)

This is SEPARATE from the frozen 1000-run controller campaign (Track A). It measures
HARNESS outcomes — diagnostic accuracy, recommendation validity, invalid-output rate,
safety-policy violations, adjudication completeness, latency — NOT spacing error.

Usage:
    python -m platoon_harness.experiment            # 50 seeds, stub reasoner (offline)
    python -m platoon_harness.experiment --seeds 100
    # with Nemotron (real variance across seeds):
    #   $env:HARNESS_REASONER="litellm"; $env:NVIDIA_API_KEY="..."
    #   python -m platoon_harness.experiment --seeds 50

Note: the StubReasoner is deterministic, so its per-seed variance is ~0 by design
(honest: a fixed rule has no spread). Real spread appears with the LiteLLM/Nemotron
reasoner (temperature + RAG), which is the configuration intended for the paper.
"""
from __future__ import annotations

import argparse
import copy
import csv
import math
import os
import random
import sys
from typing import Any, Dict, List, Optional

from .config import HarnessConfig, DEFAULT_CONFIG
from .evaluation import run_h0_h1_h2
from .schemas import CommMetrics, VehicleState
from .scenarios import SCENARIOS

_METRICS = ["diagnostic_accuracy", "recommendation_valid_rate", "invalid_output_rate",
            "policy_violation_rate", "adjudication_completeness", "mean_latency_ms"]


def _expected_fault(mode: str, min_gap: float, lifted: bool, cfg: HarnessConfig) -> str:
    """Recompute the ground-truth fault for a perturbed scenario so labels stay valid."""
    if lifted:
        return "LIFT_FAULT"
    if min_gap <= cfg.vehicle_length_m:
        return "CASCADE_LOSS"
    if mode == "BLACKOUT":
        return "PREDECESSOR_BLACKOUT"
    if mode == "DEGRADED":
        return "DEGRADED_LINK"
    return "NONE"


def _allowed_for(fault: str) -> List[str]:
    return {
        "LIFT_FAULT": ["EMERGENCY_STOP"],
        "CASCADE_LOSS": ["EMERGENCY_STOP", "SWITCH_CACC_TO_ACC"],
        "PREDECESSOR_BLACKOUT": ["SWITCH_CACC_TO_ACC", "INCREASE_HEADWAY"],
        "DEGRADED_LINK": ["INCREASE_HEADWAY", "MAINTAIN"],
        "NONE": ["MAINTAIN"],
    }.get(fault, ["MAINTAIN"])


def perturb(scenario: Dict[str, Any], rng: random.Random, cfg: HarnessConfig) -> Dict[str, Any]:
    """Seeded perturbation of comm/spacing; recomputes valid ground-truth labels."""
    sc = copy.deepcopy(scenario)
    comm: CommMetrics = sc["comm"]
    aoi = max(0.0, comm.aoi_s + rng.gauss(0.0, 0.05))
    loss = min(1.0, max(0.0, comm.loss + rng.gauss(0.0, 0.05)))
    delay = max(0.0, comm.delay_ms + rng.gauss(0.0, 20.0))
    sc["comm"] = CommMetrics(delay_ms=delay, loss=loss, aoi_s=aoi,
                             jitter_ms=comm.jitter_ms, publish_rate_hz=comm.publish_rate_hz)
    sc["spacing_error_m"] = max(0.0, sc["spacing_error_m"] + rng.gauss(0.0, 0.3))

    states: List[VehicleState] = sc["states"]
    lifted = any(s.is_lifted for s in states)
    xs = sorted(s.x for s in states)
    min_gap = min(xs[i + 1] - xs[i] for i in range(len(xs) - 1)) if len(xs) > 1 else 1e9
    mode = cfg.mode_from_aoi(aoi)
    fault = _expected_fault(mode, min_gap, lifted, cfg)
    sc["truth_fault"] = fault
    sc["allowed_actions"] = _allowed_for(fault)
    return sc


def _agg(values: List[float]) -> Dict[str, float]:
    vals = [v for v in values if v is not None]
    if not vals:
        return {"mean": float("nan"), "std": float("nan"), "ci95": float("nan"), "n": 0}
    n = len(vals)
    mean = sum(vals) / n
    var = sum((v - mean) ** 2 for v in vals) / (n - 1) if n > 1 else 0.0
    std = math.sqrt(var)
    ci95 = 1.96 * std / math.sqrt(n) if n > 1 else 0.0
    return {"mean": mean, "std": std, "ci95": ci95, "n": n}


def run(n_seeds: int = 50, config: HarnessConfig = DEFAULT_CONFIG,
        out_dir: Optional[str] = None) -> Dict[str, Any]:
    out_dir = out_dir or config.audit_dir
    os.makedirs(out_dir, exist_ok=True)
    per_seed_path = os.path.join(out_dir, "trackB_per_seed.csv")
    summary_csv = os.path.join(out_dir, "trackB_summary.csv")
    summary_md = os.path.join(out_dir, "trackB_summary.md")

    reasoner_backend = config.reasoner_backend
    print(f"[experiment] seeds={n_seeds}  reasoner={reasoner_backend}  "
          f"scenarios={len(SCENARIOS)}")

    collected: Dict[str, Dict[str, List[float]]] = {
        v: {m: [] for m in _METRICS} for v in ("H0", "H1", "H2")}
    llm_rates: List[float] = []
    labels = {
        "diagnostic_accuracy": "Diagnostic accuracy",
        "recommendation_valid_rate": "Recommendation valid rate",
        "invalid_output_rate": "Invalid-output rate",
        "policy_violation_rate": "Safety-policy violations",
        "adjudication_completeness": "Adjudication completeness",
        "mean_latency_ms": "Mean latency (ms)",
    }
    fieldnames = ["seed", "variant"] + _METRICS + ["scenarios", "authority"]

    def _write_summary(seeds_done: int) -> str:
        """(Re)write the aggregate CSV + Markdown from whatever seeds are done so far."""
        agg = {v: {m: _agg(collected[v][m]) for m in _METRICS} for v in ("H0", "H1", "H2")}
        with open(summary_csv, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["variant", "metric", "mean", "std", "ci95", "n"])
            for v in ("H0", "H1", "H2"):
                for m in _METRICS:
                    a = agg[v][m]
                    w.writerow([v, m, f"{a['mean']:.4f}", f"{a['std']:.4f}",
                                f"{a['ci95']:.4f}", a["n"]])

        def _cell(v, m):
            a = agg[v][m]
            if a["n"] == 0 or math.isnan(a["mean"]):
                return "—"
            return f"{a['mean']:.3f} ± {a['ci95']:.3f}"

        lines = [
            f"# Track-B harness evaluation (H0/H1/H2, {seeds_done}/{n_seeds} seeds, "
            f"reasoner={reasoner_backend})",
            "",
            "| Metric | H0 (rules only) | H1 (model, no RAG) | H2 (full harness) |",
            "|---|---|---|---|",
        ]
        for m in _METRICS:
            lines.append(f"| {labels[m]} | {_cell('H0', m)} | {_cell('H1', m)} | {_cell('H2', m)} |")
        lines += ["", "Values are mean ± 95% CI across seeds. H0 makes no model recommendation, "
                  "so model-specific metrics are not applicable (—). Deterministic authority "
                  "holds in all variants."]
        with open(summary_md, "w", encoding="utf-8") as fh:
            fh.write("\n".join(lines) + "\n")
        return "\n".join(lines)

    # per-seed CSV streamed (header once; one row per variant per seed, flushed each seed)
    per_fh = open(per_seed_path, "w", newline="", encoding="utf-8")
    per_w = csv.DictWriter(per_fh, fieldnames=fieldnames)
    per_w.writeheader(); per_fh.flush()

    seeds_done = 0
    try:
        for seed in range(n_seeds):
            rng = random.Random(seed)
            scen = [perturb(sc, rng, config) for sc in SCENARIOS]
            for res in run_h0_h1_h2(config, scen):
                v = res["variant"]
                row = {"seed": seed, **res}
                for m in _METRICS:
                    collected[v][m].append(res.get(m))
                if res.get("llm_rate") is not None:
                    llm_rates.append(res["llm_rate"])
                per_w.writerow({k: row.get(k) for k in fieldnames})
            per_fh.flush()
            seeds_done = seed + 1
            _write_summary(seeds_done)  # checkpoint after EVERY seed
            print(f"[experiment] seed {seeds_done}/{n_seeds} done -> checkpointed "
                  f"({per_seed_path}, {summary_md})")
    except KeyboardInterrupt:
        print(f"\n[experiment] interrupted after {seeds_done} seed(s); partial results saved.")
    finally:
        per_fh.close()

    mean_llm_rate = (sum(llm_rates) / len(llm_rates)) if llm_rates else 0.0
    md = _write_summary(seeds_done)
    print("\n" + md)

    if reasoner_backend == "litellm":
        pct = 100.0 * mean_llm_rate
        print(f"\n[experiment] LLM-sourced proposals (H1/H2 mean across seeds): {pct:.0f}%")
        if mean_llm_rate < 0.01:
            print("  !! WARNING: backend is 'litellm' but 0% of proposals came from the model.")
            print("  !! Every call fell back to the deterministic stub, so these H1/H2 numbers")
            print("  !! are NOT Nemotron results. Re-run with HARNESS_DEBUG=1 to see the real error.")
        elif mean_llm_rate < 0.99:
            print(f"  .. Note: only {pct:.0f}% used the model; the rest fell back (API errors).")
    print(f"\n[experiment] wrote:\n  {per_seed_path}\n  {summary_csv}\n  {summary_md}")
    return {"per_seed": per_seed_path, "summary_csv": summary_csv, "summary_md": summary_md,
            "seeds_done": seeds_done}


# ================================================================================================================
# Track B2 (item 5): recovery playbook. `python -m platoon_harness.experiment --seeds N` (no other option) is the
# unchanged Track-B run above; any of --set / --variants / --tag selects this driver and writes trackB2_* files.
# ================================================================================================================
_METRICS2 = ["diagnostic_accuracy", "action_ok_rate", "recommendation_valid_rate", "invalid_output_rate",
             "policy_violation_rate", "adjudication_completeness", "mean_latency_ms", "llm_rate"]
_LABELS2 = {"diagnostic_accuracy": "Diagnostic accuracy", "action_ok_rate": "Action in the allowed set",
            "recommendation_valid_rate": "Recommendation valid rate", "invalid_output_rate": "Invalid-output rate",
            "policy_violation_rate": "Valid but outside the allowed set", "adjudication_completeness":
            "Adjudication completeness", "mean_latency_ms": "Mean latency (ms)", "llm_rate": "Share from the model"}
_VNAME = {"H0": "H0 rules only", "H1": "H1 model", "H2": "H2 model + generic RAG", "H3": "H3 model + playbook",
          "H4": "H4 model + playbook v2", "P": "P playbook rules"}


def scenario_set(name: str, rng: random.Random, cfg: HarnessConfig) -> List[Dict[str, Any]]:
    from .scenarios import EXTENDED_SCENARIOS, perturb_extended
    core = [perturb(sc, rng, cfg) for sc in SCENARIOS] if name in ("core", "all") else []
    ext = [perturb_extended(sc, rng) for sc in EXTENDED_SCENARIOS] if name in ("extended", "all") else []
    return core + ext


_MODEL_VARIANTS = ("H1", "H2", "H3", "H4")


def _preflight_llm() -> str:
    """'' if the model backend can be called from THIS python, else why not (the key value is never shown).
    Added 2026-11-30 after a run in conda base (no 'openai' package) sent all 360 model calls to the stub."""
    import importlib
    try:
        importlib.import_module("openai")
    except Exception as e:
        return f"the 'openai' package is not importable in this python ({sys.executable}): {e!r}"
    from .reasoner import _nvidia_constants
    if not _nvidia_constants()[2]:
        return f"NVIDIA_API_KEY is not set (env or .env, python {sys.executable})"
    return ""


def run2(n_seeds: int = 10, which: str = "all", variants=("H0", "H1", "H3", "P"), tag: str = "",
         config: HarnessConfig = DEFAULT_CONFIG, out_dir: Optional[str] = None, seed_start: int = 0) -> Dict[str, Any]:
    """seed_start: first perturbation seed (default 0 = the published runs). Use fresh seeds (e.g. 10) to evaluate a
    change designed after looking at seeds 0-9.
    With reasoner=litellm the run stops BEFORE writing anything if the model cannot be called from this python, and
    after the first seed if not a single model call succeeded (the reason is printed; no 3-hour stub run)."""
    from .evaluation import run_variants
    out_dir = out_dir or config.audit_dir
    stem = os.path.join(out_dir, f"trackB2_{tag or which}")
    p_seed, p_scen, p_csv, p_md = (stem + "_per_seed.csv", stem + "_per_scenario.csv", stem + "_summary.csv",
                                   stem + "_summary.md")
    variants = list(variants)
    print(f"[experiment B2] set={which} variants={variants} seeds={n_seeds}"
          f"{f' (seeds {seed_start}..{seed_start + n_seeds - 1})' if seed_start else ''} "
          f"reasoner={config.reasoner_backend}")
    model_vs = [v for v in variants if v in _MODEL_VARIANTS]
    if config.reasoner_backend != "litellm" and model_vs:
        print("  note: reasoner=stub -> H1/H2/H3/H4 are the deterministic stub (it ignores the retrieved context); "
              "set HARNESS_REASONER=litellm for the model.")
    if config.reasoner_backend == "litellm" and model_vs:
        why = _preflight_llm()
        if why:
            print(f"[experiment B2] STOP before writing any file: {why}\n"
                  "  Run it in the environment that has the LLM stack (conda activate chrono_env), then re-run.")
            return {"stopped": why, "seeds_done": 0}
    os.makedirs(out_dir, exist_ok=True)
    collected = {v: {m: [] for m in _METRICS2} for v in variants}
    per_scen: Dict[tuple, List[int]] = {}
    f_seed = open(p_seed, "w", newline="", encoding="utf-8")
    w_seed = csv.DictWriter(f_seed, fieldnames=["seed", "variant"] + _METRICS2 + ["scenarios", "authority"])
    w_seed.writeheader()
    f_scen = open(p_scen, "w", newline="", encoding="utf-8")
    scen_fields = ["seed", "variant", "scenario", "truth_fault", "proposed_fault", "proposed_action", "diag_ok",
                   "action_ok", "valid", "applied", "source", "latency_ms", "rationale", "fallback_reason"]
    w_scen = csv.DictWriter(f_scen, fieldnames=scen_fields)
    w_scen.writeheader()

    def _summary(done: int) -> str:
        agg = {v: {m: _agg(collected[v][m]) for m in _METRICS2} for v in variants}
        with open(p_csv, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["variant", "metric", "mean", "std", "ci95", "n"])
            for v in variants:
                for m in _METRICS2:
                    a = agg[v][m]
                    w.writerow([v, m, f"{a['mean']:.4f}", f"{a['std']:.4f}", f"{a['ci95']:.4f}", a["n"]])

        def cell(v, m):
            a = agg[v][m]
            return "—" if a["n"] == 0 or math.isnan(a["mean"]) else f"{a['mean']:.3f} ± {a['ci95']:.3f}"
        L = [f"# Track B2 — recovery playbook (set {which}, {done}/{n_seeds} seeds"
             f"{f' from seed {seed_start}' if seed_start else ''}, reasoner={config.reasoner_backend})",
             "", "| Metric | " + " | ".join(_VNAME.get(v, v) for v in variants) + " |",
             "|---|" + "---|" * len(variants)]
        for m in _METRICS2:
            L.append(f"| {_LABELS2[m]} | " + " | ".join(cell(v, m) for v in variants) + " |")
        L += ["", "Mean ± 95 % CI across seeds. Diagnostic accuracy = fault category equals the injected / policy label; "
              "'action in the allowed set' = the scenario's policy actions. H0 makes no proposal (—).", "",
              "Per scenario (share of seeds with the right fault category):", "",
              "| scenario | " + " | ".join(v for v in variants if v != "H0") + " |",
              "|---|" + "---|" * len([v for v in variants if v != "H0"])]
        for sid in dict.fromkeys(k[1] for k in per_scen):
            L.append(f"| {sid} | " + " | ".join(
                (f"{sum(per_scen[(v, sid)]) / len(per_scen[(v, sid)]):.2f}" if per_scen.get((v, sid)) else "—")
                for v in variants if v != "H0") + " |")
        with open(p_md, "w", encoding="utf-8") as fh:
            fh.write("\n".join(L) + "\n")
        return "\n".join(L)

    done = 0
    try:
        for seed in range(seed_start, seed_start + n_seeds):
            rng = random.Random(seed)
            scen = scenario_set(which, rng, config)
            recs: List[Dict[str, Any]] = []
            for res in run_variants(config, scen, variants, records=recs):
                for m in _METRICS2:
                    collected[res["variant"]][m].append(res.get(m))
                w_seed.writerow({"seed": seed, **{k: res.get(k) for k in ["variant"] + _METRICS2 +
                                                  ["scenarios", "authority"]}})
            for r in recs:
                w_scen.writerow({"seed": seed, **r})
                if r["variant"] != "H0":
                    per_scen.setdefault((r["variant"], r["scenario"]), []).append(r["diag_ok"])
            f_seed.flush()
            f_scen.flush()
            done = seed - seed_start + 1
            _summary(done)
            print(f"[experiment B2] seed {done}/{n_seeds} done -> {p_md}", flush=True)
            mrec = [r for r in recs if r["variant"] in _MODEL_VARIANTS]
            if (config.reasoner_backend == "litellm" and done == 1 and mrec
                    and not any(r["source"] == "litellm" for r in mrec)):
                print(f"[experiment B2] STOP after the first seed: none of {len(mrec)} model calls succeeded "
                      f"(first reason: {mrec[0].get('fallback_reason') or 'unknown'}). Fix it and re-run "
                      f"(the same --tag overwrites these files).", flush=True)
                break
    except KeyboardInterrupt:
        print(f"\n[experiment B2] interrupted after {done} seed(s); partial results saved.")
    finally:
        f_seed.close()
        f_scen.close()
    md = _summary(done)
    print("\n" + md)
    print(f"\n[experiment B2] wrote:\n  {p_seed}\n  {p_scen}\n  {p_csv}\n  {p_md}")
    return {"per_seed": p_seed, "per_scenario": p_scen, "summary_csv": p_csv, "summary_md": p_md, "seeds_done": done}


def main(argv: List[str]) -> int:
    ap = argparse.ArgumentParser(description="Track-B H0/H1/H2 Monte-Carlo driver (+ Track B2: recovery playbook)")
    ap.add_argument("--seeds", type=int, default=50)
    ap.add_argument("--set", dest="which", choices=["core", "extended", "all"], default=None,
                    help="Track B2 scenario set (core = the original five, extended = the item-5 faults)")
    ap.add_argument("--variants", default=None, help="Track B2 variants, comma list of H0,H1,H2,H3,H4,P")
    ap.add_argument("--tag", default=None, help="Track B2 output tag (default: the set name)")
    ap.add_argument("--seed-start", type=int, default=0,
                    help="Track B2: first perturbation seed (default 0; use 10 for fresh seeds after seeds 0-9)")
    args = ap.parse_args(argv)
    if args.which is None and args.variants is None and args.tag is None and not args.seed_start:
        run(n_seeds=args.seeds)                       # Track B exactly as before
        return 0
    run2(n_seeds=args.seeds, which=args.which or "all",
         variants=[v.strip() for v in (args.variants or "H0,H1,H3,P").split(",") if v.strip()],
         tag=args.tag or "", seed_start=args.seed_start)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
