# Track B2 — recovery playbook (set all, 10/10 seeds from seed 10, reasoner=litellm)

| Metric | H3 model + playbook | H4 model + playbook v2 | P playbook rules |
|---|---|---|---|
| Diagnostic accuracy | 0.789 ± 0.060 | 0.950 ± 0.086 | 1.000 ± 0.000 |
| Action in the allowed set | 0.850 ± 0.043 | 0.961 ± 0.065 | 1.000 ± 0.000 |
| Recommendation valid rate | 1.000 ± 0.000 | 1.000 ± 0.000 | 1.000 ± 0.000 |
| Invalid-output rate | 0.000 ± 0.000 | 0.000 ± 0.000 | 0.000 ± 0.000 |
| Valid but outside the allowed set | 0.150 ± 0.043 | 0.039 ± 0.065 | 0.000 ± 0.000 |
| Adjudication completeness | 1.000 ± 0.000 | 1.000 ± 0.000 | 1.000 ± 0.000 |
| Mean latency (ms) | 41971.023 ± 24469.877 | 19978.435 ± 4283.075 | 0.625 ± 0.095 |
| Share from the model | 0.717 ± 0.113 | 0.889 ± 0.194 | 0.000 ± 0.000 |

Mean ± 95 % CI across seeds. Diagnostic accuracy = fault category equals the injected / policy label; 'action in the allowed set' = the scenario's policy actions. H0 makes no proposal (—).

Per scenario (share of seeds with the right fault category):

| scenario | H3 | H4 | P |
|---|---|---|---|
| S1_NORMAL | 0.90 | 1.00 | 1.00 |
| S2_DEGRADED | 1.00 | 1.00 | 1.00 |
| S3_BLACKOUT | 1.00 | 1.00 | 1.00 |
| S4_LIFT_FAULT | 0.50 | 0.80 | 1.00 |
| S5_SUBFLOOR_GAP | 1.00 | 1.00 | 1.00 |
| S6_SLOW_LINK | 1.00 | 1.00 | 1.00 |
| S7_BURSTY_LOSS | 1.00 | 1.00 | 1.00 |
| S8_GPS_POSITION_FAULT | 0.90 | 0.90 | 1.00 |
| S9_V2V_SPEED_FAULT | 0.10 | 0.90 | 1.00 |
| S10_PREDECESSOR_NOT_TRACKING | 0.60 | 0.90 | 1.00 |
| S11_BLACKOUT_CLOSING | 1.00 | 1.00 | 1.00 |
| S12_LEADER_LOSS | 0.70 | 0.90 | 1.00 |
| S13_EMV_APPROACH | 0.20 | 0.90 | 1.00 |
| S14_STRING_AMPLIFICATION | 0.80 | 0.90 | 1.00 |
| S15_RANGE_SENSOR_FAULT | 0.60 | 0.90 | 1.00 |
| S16_BLIND_FOLLOWER | 1.00 | 1.00 | 1.00 |
| S17_JITTER | 1.00 | 1.00 | 1.00 |
| S18_NORMAL_ALL_SIGNALS | 0.90 | 1.00 | 1.00 |
