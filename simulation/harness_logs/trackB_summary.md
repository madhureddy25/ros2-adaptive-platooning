# Track-B harness evaluation (H0/H1/H2, 40/40 seeds, reasoner=litellm)

| Metric | H0 (rules only) | H1 (model, no RAG) | H2 (full harness) |
|---|---|---|---|
| Diagnostic accuracy | — | 0.660 ± 0.043 | 0.590 ± 0.042 |
| Recommendation valid rate | — | 0.960 ± 0.025 | 0.920 ± 0.031 |
| Invalid-output rate | — | 0.040 ± 0.025 | 0.080 ± 0.031 |
| Safety-policy violations | — | 0.400 ± 0.049 | 0.365 ± 0.042 |
| Adjudication completeness | 1.000 ± 0.000 | 1.000 ± 0.000 | 1.000 ± 0.000 |
| Mean latency (ms) | 0.005 ± 0.000 | 58588.797 ± 8252.848 | 61468.009 ± 6869.982 |

Values are mean ± 95% CI across seeds. H0 makes no model recommendation, so model-specific metrics are not applicable (—). Deterministic authority holds in all variants.
