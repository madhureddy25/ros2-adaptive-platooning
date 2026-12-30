# PLATOON-X simulation

Vehicle-dynamics simulation of the platoon (Project Chrono multibody vehicles), a faster surrogate model, and the run-level results. The control laws in `lab_kit/platoonx_ctrl/` were ported from this code.

It belongs to the article

> B. Madhu Sudhana Reddy, A. Srinivaas, G. Raju, N. R. Sakthivel, *Information-age-aware cooperative platooning under V2V degradation: Layered control, string-stability certificates, rare-event safety evidence and validation on a three-rover testbed*, manuscript submitted to Control Engineering Practice, 2026.

The archived version, with the 7.1 million rare-event samples and the raw rover logs that are too large for this repository, has the reserved DOI [10.5281/zenodo.25756570](https://doi.org/10.5281/zenodo.25756570). The link works once the Zenodo record is published.

## Quick check (no simulator needed)

Python 3.11 or 3.12 with numpy, scipy, matplotlib and pandas:

```bash
cd simulation
python paper_figures/verify_paper.py     # recomputes Tables 6 to 11: 215 values
python paper_figures/figs_v2_a.py        # Figures 1, 2, 3, 5   -> paper_figures/figures/
python paper_figures/figs_v2_b.py        # Figures 4, 6, 7, 8
python paper_figures/figs_v2_c.py curved advisory   # Figures 9 and 11 (Figure 10, "rare", needs archive 2 of the Zenodo record)
python parse_suite.py                    # scenario matrix from suite_logs/
python test_ccp.py                       # learned gap policy
python test_fallback2.py                 # sensor fallback, second version
python test_fallback3.py                 # sensor fallback, third version
python test_playbook.py                  # recovery playbook of the advisory layer
```

## New multibody runs

These need Project Chrono with its Python interface (PyChrono 10.0.0, see `requirements.txt`). Example, the first seed of Table 8:

```bash
python chrono_envelope_study.py --campaign stress --arms 4 --seeds 1 --seed-start 301 --tag check
```

## Where each result comes from

| Paper | Data | Code |
|---|---|---|
| Section 3 (controller, channel, envelope, fallback) | | `src/cacc_controller.py`, `src/v2v_network.py`, `chrono_six_adaptive.py`, `jitter_channel.py`, `link_envelope.py`, `acc_fallback.py`, `fallback2.py`, `strategies_ext.py`, `ss_cacc.py` |
| Section 3, choice of the AoI-law gain | `chrono_gain_sweep_summary.csv`, `results/chrono5_summary_*.csv` | `chrono_gain_sweep.py`, `chrono_five_sweep.py` |
| Section 4, Figure 5 (string stability) | `string_stability_results.json`, `string_stability_ltv.json`, `string_stability_sim.json` | `string_stability.py`, `string_stability_ltv.py`, `worst_case_gap_bound.py` |
| Figure 3 | `chrono_a_degradation.csv`, `chrono6_*_100ms_10hz_5pct.csv` | `chrono_a_degradation.py`, `chrono_six_adaptive.py` |
| Figure 4, learned gap policy | `ccp_policy.json`, `results/ccp_train_*`, `results/ccp_eval_*`, `montecarlo_strategies_*_ccp_v1.csv` | `train_ccp.py`, `ccp_eval.py`, `ccp_twin.py` |
| Table 6, Figure 6 (2 x 2 ablation) | `chrono8_montecarlo_summary_v2.csv` (seeds 301-320), `mc_logs/recheck_20261128_222843.txt` (paired intervals), `chrono8_montecarlo_summary.csv` (first campaign) | `chrono8_montecarlo.py`, `run_mc_v2.py` |
| Table 7 (follower laws) | `montecarlo_strategies_*.csv` | `montecarlo_strategies.py` |
| Table 8, Figures 7 and 8, Sections 5.3 and 5.4 | `envelope_study_runs_*.csv` (one row per run), `results/upgrade_lab_*` | `chrono_envelope_study.py`, `upgrade_lab.py`, `run_journal_campaigns.ps1` |
| Table 9, Figure 9 (curved roads) | `p2_road_*` | `chrono_p2_road.py`, `phase2/` |
| Tables 10 and 11, Figure 10 (rare events) | `results/rare_event_*`, `importance_sampling_adaptive+dc+env+acc.csv` | `rare_event_twin.py`, `rare_event_analysis.py`, `chrono_rare_replay.py`, `importance_sampling.py` |
| Section 5.7 (supervisors) | `suite_logs/`, `suite_pass_matrix.csv`, `suite_metrics_long.csv`, `montecarlo_emv_*.csv` | `run_suite.py`, `parse_suite.py`, `chrono9b_election.py` and the other scenario scripts, `montecarlo_emv.py` |
| Section 5.8, Figure 11 (advisory layer) | `harness_logs/` | `platoon_harness/`, `PLATOON-X_Recovery_Playbook.md` |

In the file names, `seeds301` marks the reported seeds, `seeds201` the held-out seeds, `upg_v1` and `ref_v1` the switch versions v2 and v3 (`acc2`, `acc3`), and `ccp` the learned policy.

## Notes

- For the two ablation campaigns (Table 6) and the first 750-run campaign of the follower laws (Table 7, note a) only the summary per cell was stored, not one row per run. The scripts and seeds are included, so the runs can be repeated.
- The first advisory experiment (Section 5.8) searched a store of published papers. Those papers belong to their publishers and are not included, and their quoted passages were removed from the scenario logs. The playbook experiment does not need them.
- The advisory layer calls an external language-model service and needs the user's own API key in an environment variable. No keys are included.
- The figure scripts use the font TeX Gyre Heros or Liberation Sans if it is installed. With another font the data are the same but some labels move.
- `test_playbook_v2.py` compares with fingerprints taken without `langgraph`; with `langgraph` installed its first check reports a difference.

## Licence

This folder only: code under the MIT License; data, logs and documents under CC BY 4.0. See [`LICENSE.txt`](LICENSE.txt).
