# Rover runs - P9NL (3 runs)

Mean +- 95 % CI over seeds (t distribution). a/c/e/f = adaptive gap / delay compensation / envelope / ACC fallback on (1) or off (0).

| stage | arm | cond | n | R2_rms_gap_err_m | R3_rms_gap_err_m | R2_min_gap_m | R3_min_gap_m | string_R2_R1_peak | string_R3_R2_peak | R2_jerk_rms | R3_jerk_rms | R2_acc_share_pct | R3_acc_share_pct | R2_age_mean_ms | R3_age_mean_ms | R2_age_max_ms | R3_loop_p99_ms | outcomes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| P9NL | consensus a1 c1 e1 f0 | nom | 1 | 0.615 | 0.027 | 0.866 | 0.828 | 0.876 | 1.148 | 0.216 | 0.223 | 0.000 | 0.000 | 70.628 | 31.043 | 73.000 | 9.640 | all DONE |
| P9NL | dmpc a1 c1 e1 f0 | deg | 1 | 0.809 | 0.126 | 0.861 | 0.862 | 0.944 | 0.915 | 0.291 | 0.270 | 0.000 | 0.000 | 193.857 | 259.280 | 419.400 | 12.480 | all DONE |
| P9NL | dmpc a1 c1 e1 f0 | nom | 1 | 0.593 | 0.026 | 0.857 | 0.861 | 0.577 | 1.000 | 0.396 | 0.369 | 0.000 | 0.000 | 32.890 | 62.504 | 125.100 | 9.890 | all DONE |
