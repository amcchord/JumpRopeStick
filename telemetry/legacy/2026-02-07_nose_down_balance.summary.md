# Run summary: 2026-02-07_nose_down_balance.jsonl
source=legacy-log schema=6B2C7583 created=2026-11-28T00:00:00Z
notes: Legacy web-log capture. Partial samples (IMU ~2 Hz, BAL ~4 Hz while balancing, Drive ~2 Hz), no seq; sample mode inferred from NoseDown/SelfRight lines (idle before the first). Pitch is atan2-wrapped to +-pi.

- Duration 41.97 s (t_ms 128695-170664), 211 samples (partial, legacy log lines)
- Gaps (>= 1 s without samples): 4; t=0.51s no samples for 1.0 s; t=2.81s no samples for 4.6 s; t=30.64s no samples for 1.0 s; t=37.90s no samples for 1.0 s
- t_s below is seconds from the first record.

## Mode timeline (12 segments)
0.00 idle (12.89s) -> 12.89 nd_tipping (1.20s) -> 14.09 nd_balancing (2.46s) -> 16.55 nd_tipping (0.85s) -> 17.41 nd_balancing (0.22s) -> 17.63 nd_tipping (0.80s) -> 18.43 nd_balancing (13.46s) -> 31.89 nd_tipping (0.80s) -> 32.69 nd_balancing (2.43s) -> 35.11 nd_tipping (0.81s) -> 35.93 nd_balancing (0.16s) -> 36.09 nd_tipping (5.88s)

## Per-mode stats (mean / rms / min / max)
| mode | segs | time_s | n | pitch_rad | bal_err_rad | arm_trk_rms_rad L/R | peak_abs_tau_nm L/R | drive_abs_mean L/R |
|---|---|---|---|---|---|---|---|---|
| nd_balancing | 5 | 18.73 | 143 | -1.409 / 2.461 / -3.136 / 3.114 | -0.155 / 2.045 / -4.690 / 1.560 | - | - | 0.00 / 0.00 |
| idle | 1 | 12.89 | 31 | 0.068 / 0.078 / 0.005 / 0.152 | - | - | - | 0.00 / 0.00 |
| nd_tipping | 6 | 10.35 | 37 | -0.543 / 1.080 / -2.622 / 0.075 | - | - | - | 0.00 / 0.00 |

## Events (21)
- 12.89 mode idle->nd_tipping
- 14.09 balance_engaged pitch_rad=-1.314; mode nd_tipping->nd_balancing
- 16.55 balance_lost pitch_rad=-0.300; mode nd_balancing->nd_tipping
- 17.41 balance_engaged pitch_rad=-3.065; mode nd_tipping->nd_balancing
- 17.63 balance_lost pitch_rad=-0.016; mode nd_balancing->nd_tipping
- 18.43 balance_engaged pitch_rad=-1.379; mode nd_tipping->nd_balancing
- 31.89 balance_lost pitch_rad=-0.091; mode nd_balancing->nd_tipping
- 32.69 balance_engaged pitch_rad=-1.422; mode nd_tipping->nd_balancing
- 35.11 balance_lost pitch_rad=-0.035; mode nd_balancing->nd_tipping
- 35.93 balance_engaged pitch_rad=-3.033; mode nd_tipping->nd_balancing
- 36.09 balance_lost pitch_rad=-0.110; mode nd_balancing->nd_tipping

## Faults / warnings
- balance_lost x5

## Logs: 123 lines (Main 54, Controller 32, NoseDown 22, Motor 10, Trim 5)
