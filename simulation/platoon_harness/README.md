# platoon_harness — AI Agent Harness layer (Phase-1, additive)

An **advisory-only** AI agent harness for the Adaptive Cooperative Platooning project.
It wraps an LLM (Nemotron via LiteLLM) so it can *diagnose* communication-degradation
incidents and *propose* recovery, while the project's **deterministic supervisor keeps
final authority**. The AI never commands a vehicle.

> **Invariants:** `executed == safety-approved` and `applied == deterministic(proposed)`.

## Why it's safe to add
- **Additive only** — this package sits beside `src/`, imports from it read-only, and
  never edits frozen controller code.
- **Read-sim / propose-only** — tools are read-only except `propose_recovery_action`,
  which just submits a typed proposal to the validator.
- **Deterministic authority** — every proposal is routed to `PlatoonSupervisor` (M4) /
  `SafetyArbiter` (4.6 m floor). If those can't be imported, a deterministic fallback
  with the same contract is used, so the invariants always hold.
- **No secrets in code** — LiteLLM reads `NEMOTRON_API_KEY` from the environment; this
  package never reads, prints, or logs the key.
- **Off the control loop** — invoked on a detected fault/mode-change, never every tick,
  so advisory latency never blocks the CACC loop.

## Run the offline self-test (no network, no API key, no heavy deps)
```bash
cd simulation
python -m platoon_harness.selftest
```
It drives all fixed scenarios through the full loop, checks the sub-floor-gap scenario
forces a deterministic `EMERGENCY_STOP`, checks a malformed proposal is rejected, and
prints the H0/H1/H2 evaluation.

## Module map (ETCLOVG responsibilities)
| File | Responsibility |
|------|----------------|
| `telemetry.py` | Execution env + tool interface — read vehicle/V2V state (read-only) |
| `context_manager` (in `telemetry.py`) | Context mgmt — compact `IncidentContext` |
| `knowledge.py` | Memory — ChromaDB playbook retrieval (M3 RAG) + session history |
| `tools.py` | Tool registry — the tiny set of functions the model may call |
| `reasoner.py` | Advisory model — `StubReasoner` (offline) / `LiteLLMReasoner` (Nemotron) |
| `runtime.py` | Lifecycle/orchestration — the per-incident loop (LangGraph = M4 on your box) |
| `validator.py` | Verification — schema + enum + bounds gates |
| `safety_interface.py` | Governance — route to `PlatoonSupervisor`/`SafetyArbiter`, get verdict |
| `audit.py` | Observability — one JSONL record per decision |
| `evaluation.py` | H0/H1/H2 Track-B driver over `scenarios.py` |

## Build sequence (ratchet)
- **v0.1 (done here)** telemetry + bare loop + validator + authority + audit + selftest.
- **v0.2** flip `HARNESS_REASONER=litellm`; wire real ChromaDB via `KnowledgeBase`.
- **v0.3** add CrewAI generator→evaluator crew for hard scenarios (fault recovery,
  leader re-election, EMV preemption).
- **v0.4** token control (bounded previews / tool-output offloading) + full tracing.
- **v0.5 (done)** Monte-Carlo H0/H1/H2 across seeds → paper-ready CSV + Markdown table:
  ```powershell
  python -m platoon_harness.experiment --seeds 50     # stub (offline)
  # real spread (paper config):
  $env:HARNESS_REASONER="litellm"; $env:NVIDIA_API_KEY="..."
  python -m platoon_harness.experiment --seeds 50
  ```
  Writes `harness_logs/trackB_per_seed.csv`, `trackB_summary.csv`, `trackB_summary.md`.
  The stub is deterministic (≈0 spread by design); real variance appears with Nemotron.

## Evaluation — two tracks, never mixed
- **Track A (frozen):** the 1000-run controller campaign stays the *controller* evidence
  (RMS spacing, min-gap, velocity amp, collisions). The harness does **not** touch it.
- **Track B (new):** `evaluation.run_h0_h1_h2()` measures *harness* outcomes —
  diagnostic accuracy, recommendation validity, invalid-output rate, policy violations,
  adjudication completeness, latency.

## Switching on the real model (v0.2)
The LiteLLM reasoner reuses the crew's config from `src/agents/crew.py`
(`NVIDIA_BASE_URL`, `NVIDIA_MODEL`, `NVIDIA_API_KEY`) and the same OpenAI-compatible
routing as `platoonx_behavior_hook.py`. You only set the key you already use:
```powershell
$env:NVIDIA_API_KEY   = "your-real-key"   # same key the crew uses; never logged
$env:HARNESS_REASONER = "litellm"
python -m platoon_harness.replay_csv chrono6_adaptive_dc_100ms_10hz_5pct.csv
```
No model string needed — it comes from the crew. Needs `pip install litellm`. If the key
or litellm is missing, it falls back to the deterministic stub. Back to offline:
`$env:HARNESS_REASONER = "stub"`.

### v0.3 — CrewAI diagnosis/explanation stage
Your `DiagnosticCrew` (M5.3b) is advisory-only: it EXPLAINS the deterministic decision
and grounds it in RAG; it never proposes actions. The harness runs it *after*
adjudication (the "evaluator" half of the generator→evaluator split) and attaches the
diagnosis to each audit record. Off by default; turn on with:
```powershell
$env:HARNESS_CREW = "on"      # + NVIDIA_API_KEY for the crewai-llm narrative
```
Without crewai/key it uses the crew's own deterministic-fallback narrative.

## Honest scope
The harness improves *diagnosis, validity, and traceability* under a preserved safety
guarantee. It does **not** by itself lower RMS spacing error, and it is not "adaptive"
in the learning sense — it does experience-informed reasoning with controlled memory
updates. Every benefit must be shown via H0/H1/H2, not assumed.

## v0.6 — recovery playbook keyed to fault signatures (item 5, 2026-11-30)

Track B showed the generic RAG corpus lowering diagnostic accuracy (0.59 vs 0.66 without it). Its query depends on the
comms mode only, so different faults get the same chunks. The playbook replaces that context with 16 curated entries
keyed to measured signals (information age, range sensor vs V2V, predecessor tracking, heartbeats, EMV beacon, string
monitor, lift flag, gap). Full reference: `PLATOON-X_Recovery_Playbook.md` (generated from `recovery_playbook.json`).

| file | what |
|---|---|
| `recovery_playbook.json` | the entries: signature, diagnosis, action, also-allowed, what the vehicle layer does, do-not, evidence |
| `playbook.py` | `match()`, `retrieve()` (model context), `PlaybookReasoner` (deterministic, variant P), `LiveAdvisor` (print-only), `--markdown` |
| `scenarios.py` | + 13 extended scenarios with an injected fault, `perturb_extended()` |
| `evaluation.py` | + `run_variants()`: H0, H1, H2 (generic RAG), H3 (model + playbook), P (playbook rules), per-scenario records |
| `experiment.py` | + `--set core/extended/all`, `--variants`, `--tag` -> `harness_logs/trackB2_<tag>_*` (Track B files untouched) |
| `schemas.py`, `validator.py`, `reasoner.py`, `telemetry.py`, `knowledge.py`, `config.py`, `runtime.py` | additive: optional `signals` / `extended` on the incident, extended fault vocabulary and prompt only for extended incidents, `HARNESS_RETRIEVAL=playbook` |

The original Track-B path is byte-identical (stub results, perturbed seeds, the exact model request, validator output —
checked against the previous version). `chrono_six_adaptive.py --watch` (or `PLATOONX_PLAYBOOK=1`) prints live
playbook advisories per follower; they only read state (results identical with them on and off).

```powershell
python test_playbook.py                                                          # 9/9, no model
python -m platoon_harness.experiment --set all --variants H0,H1,P --seeds 50 --tag offline     # seconds, no model
# with Nemotron (key in .env exactly as for Track B):
$env:HARNESS_REASONER = "litellm"
python -m platoon_harness.experiment --set extended --variants H3 --seeds 1 --tag smoke        # ~15 min
python -m platoon_harness.experiment --set all --variants H0,H1,H3,P --seeds 10 --tag nemotron_v1   # ~6 h
python -m platoon_harness.experiment --set all --variants H2 --seeds 10 --tag nemotron_h2           # optional, ~3 h
```
Offline (deterministic): playbook rules 1.000 diagnosis / 1.000 allowed actions on 18 incidents x 50 seeds (a coverage
and noise-robustness check — the labels encode the same policy); the original rule stub 0.556 / 0.661 (it misses the
lift fault at a safe gap and the 7 extended faults that are not a comms mode — position and speed faults, predecessor
not tracking, leader loss, EMV, string amplification, sensor fault — and stops short of EMERGENCY_STOP for the blind
follower). The model result (H3 vs H1/H2) needs the Nemotron run.
