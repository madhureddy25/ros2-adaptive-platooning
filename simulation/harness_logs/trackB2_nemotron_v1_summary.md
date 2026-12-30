# Track B2 — recovery playbook (set all, 10/10 seeds, reasoner=litellm)

| Metric | H0 rules only | H1 model | H3 model + playbook | P playbook rules |
|---|---|---|---|---|
| Diagnostic accuracy | — | 0.584 ± 0.052 | 0.855 ± 0.033 | 1.000 ± 0.000 |
| Action in the allowed set | — | 0.561 ± 0.057 | 0.905 ± 0.033 | 1.000 ± 0.000 |
| Recommendation valid rate | — | 0.994 ± 0.011 | 1.000 ± 0.000 | 1.000 ± 0.000 |
| Invalid-output rate | — | 0.006 ± 0.011 | 0.000 ± 0.000 | 0.000 ± 0.000 |
| Valid but outside the allowed set | — | 0.433 ± 0.058 | 0.095 ± 0.033 | 0.000 ± 0.000 |
| Adjudication completeness | 1.000 ± 0.000 | 1.000 ± 0.000 | 1.000 ± 0.000 | 1.000 ± 0.000 |
| Mean latency (ms) | 0.005 ± 0.002 | 42879.933 ± 25320.206 | 27815.975 ± 1826.938 | 0.230 ± 0.024 |
| Share from the model | — | 0.733 ± 0.093 | 0.855 ± 0.047 | 0.000 ± 0.000 |

Mean ± 95 % CI across seeds. Diagnostic accuracy = fault category equals the injected / policy label; 'action in the allowed set' = the scenario's policy actions. H0 makes no proposal (—).

Per scenario (share of seeds with the right fault category):

| scenario | H1 | H3 | P |
|---|---|---|---|
| S1_NORMAL | 0.60 | 1.00 | 1.00 |
| S2_DEGRADED | 1.00 | 1.00 | 1.00 |
| S3_BLACKOUT | 1.00 | 1.00 | 1.00 |
| S4_LIFT_FAULT | 0.80 | 0.20 | 1.00 |
| S5_SUBFLOOR_GAP | 0.10 | 1.00 | 1.00 |
| S6_SLOW_LINK | 1.00 | 1.00 | 1.00 |
| S7_BURSTY_LOSS | 1.00 | 1.00 | 1.00 |
| S8_GPS_POSITION_FAULT | 0.40 | 1.00 | 1.00 |
| S9_V2V_SPEED_FAULT | 0.20 | 0.60 | 1.00 |
| S10_PREDECESSOR_NOT_TRACKING | 0.30 | 0.80 | 1.00 |
| S11_BLACKOUT_CLOSING | 1.00 | 1.00 | 1.00 |
| S12_LEADER_LOSS | 0.00 | 0.90 | 1.00 |
| S13_EMV_APPROACH | 0.00 | 0.20 | 1.00 |
| S14_STRING_AMPLIFICATION | 0.20 | 0.90 | 1.00 |
| S15_RANGE_SENSOR_FAULT | 0.20 | 0.80 | 1.00 |
| S16_BLIND_FOLLOWER | 1.00 | 1.00 | 1.00 |
| S17_JITTER | 0.70 | 1.00 | 1.00 |
| S18_NORMAL_ALL_SIGNALS | 1.00 | 1.00 | 1.00 |
