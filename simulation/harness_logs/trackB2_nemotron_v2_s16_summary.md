# Track B2 — recovery playbook (set all, 1/1 seeds from seed 16, reasoner=litellm)

| Metric | H3 model + playbook | H4 model + playbook v2 | P playbook rules |
|---|---|---|---|
| Diagnostic accuracy | 0.944 ± 0.000 | 0.944 ± 0.000 | 1.000 ± 0.000 |
| Action in the allowed set | 0.944 ± 0.000 | 0.944 ± 0.000 | 1.000 ± 0.000 |
| Recommendation valid rate | 1.000 ± 0.000 | 1.000 ± 0.000 | 1.000 ± 0.000 |
| Invalid-output rate | 0.000 ± 0.000 | 0.000 ± 0.000 | 0.000 ± 0.000 |
| Valid but outside the allowed set | 0.056 ± 0.000 | 0.056 ± 0.000 | 0.000 ± 0.000 |
| Adjudication completeness | 1.000 ± 0.000 | 1.000 ± 0.000 | 1.000 ± 0.000 |
| Mean latency (ms) | 25007.756 ± 0.000 | 28188.151 ± 0.000 | 1.184 ± 0.000 |
| Share from the model | 1.000 ± 0.000 | 0.889 ± 0.000 | 0.000 ± 0.000 |

Mean ± 95 % CI across seeds. Diagnostic accuracy = fault category equals the injected / policy label; 'action in the allowed set' = the scenario's policy actions. H0 makes no proposal (—).

Per scenario (share of seeds with the right fault category):

| scenario | H3 | H4 | P |
|---|---|---|---|
| S1_NORMAL | 1.00 | 1.00 | 1.00 |
| S2_DEGRADED | 1.00 | 1.00 | 1.00 |
| S3_BLACKOUT | 1.00 | 1.00 | 1.00 |
| S4_LIFT_FAULT | 0.00 | 0.00 | 1.00 |
| S5_SUBFLOOR_GAP | 1.00 | 1.00 | 1.00 |
| S6_SLOW_LINK | 1.00 | 1.00 | 1.00 |
| S7_BURSTY_LOSS | 1.00 | 1.00 | 1.00 |
| S8_GPS_POSITION_FAULT | 1.00 | 1.00 | 1.00 |
| S9_V2V_SPEED_FAULT | 1.00 | 1.00 | 1.00 |
| S10_PREDECESSOR_NOT_TRACKING | 1.00 | 1.00 | 1.00 |
| S11_BLACKOUT_CLOSING | 1.00 | 1.00 | 1.00 |
| S12_LEADER_LOSS | 1.00 | 1.00 | 1.00 |
| S13_EMV_APPROACH | 1.00 | 1.00 | 1.00 |
| S14_STRING_AMPLIFICATION | 1.00 | 1.00 | 1.00 |
| S15_RANGE_SENSOR_FAULT | 1.00 | 1.00 | 1.00 |
| S16_BLIND_FOLLOWER | 1.00 | 1.00 | 1.00 |
| S17_JITTER | 1.00 | 1.00 | 1.00 |
| S18_NORMAL_ALL_SIGNALS | 1.00 | 1.00 | 1.00 |
