### range: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|------:|:--------------|-----------------------:|
|           4 |          5.23 | +1.43 ± 0.36*        |          3.05 | -0.74 ± 0.29*        |  3.95 | +0.16 ± 0.10* |                   3.8  |
|           6 |          5.23 | +1.76 ± 0.38*        |          3.05 | -0.42 ± 0.23*        |  3.64 | +0.17 ± 0.22  |                   3.47 |
|           8 |          5.23 | +2.00 ± 0.46*        |          3.05 | -0.17 ± 0.09*        |  3.28 | +0.05 ± 0.12  |                   3.22 |
|          10 |          5.23 | +2.05 ± 0.45*        |          3.05 | -0.13 ± 0.08*        |  3.2  | +0.02 ± 0.11  |                   3.18 |
|          15 |          5.23 | +2.08 ± 0.46*        |          3.05 | -0.10 ± 0.12         |  3.14 | -0.00 ± 0.12  |                   3.15 |

### teamsize: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   KCF | KCF - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|------:|:-------------|-----------------------:|
|           3 |          5.23 | +1.76 ± 0.38*        |          3.05 | -0.42 ± 0.23*        |  3.64 | +0.17 ± 0.22 |                   3.47 |
|           5 |          4.99 | +2.30 ± 0.46*        |          2.08 | -0.61 ± 0.34*        |  2.75 | +0.06 ± 0.18 |                   2.69 |
|           8 |          5.14 | +2.80 ± 0.48*        |          2.07 | -0.27 ± 0.15*        |  2.37 | +0.04 ± 0.13 |                   2.33 |
|          10 |          5.32 | +3.05 ± 0.51*        |          2.16 | -0.12 ± 0.24         |  2.43 | +0.15 ± 0.24 |                   2.28 |

### loss: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|         0   |          5.23 | +1.76 ± 0.38*        |          3.05 | -0.42 ± 0.23*        |                   3.47 |
|         0.1 |          5.23 | +1.83 ± 0.39*        |          3.31 | -0.09 ± 0.34         |                   3.4  |
|         0.2 |          5.23 | +1.83 ± 0.40*        |          3.29 | -0.10 ± 0.33         |                   3.4  |
|         0.4 |          5.23 | +1.92 ± 0.40*        |          3.33 | +0.02 ± 0.33         |                   3.31 |
|         0.6 |          5.23 | +1.83 ± 0.39*        |          3.35 | -0.05 ± 0.25         |                   3.4  |

### carryspeed: RMSE (m), paired difference from ours (* = significant)

| condition   |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| 0.6         |          5.19 | +1.38 ± 0.41*        |          3.64 | -0.18 ± 0.22         |                   3.81 |
| 1.2         |          5.23 | +1.76 ± 0.38*        |          3.05 | -0.42 ± 0.23*        |                   3.47 |
| 2.4         |          5.51 | +1.43 ± 0.33*        |          3.51 | -0.57 ± 0.26*        |                   4.08 |
| teleport    |          6.44 | +0.68 ± 0.29*        |          6.03 | +0.27 ± 0.62         |                   5.76 |

### team size: communication cost per run (mean)

|   condition | strategy      |   messages_sent |   bytes_sent |
|------------:|:--------------|----------------:|-------------:|
|           3 | centralized   |            9593 |  3.85624e+06 |
|           3 | decentralized |           10890 |  1.71237e+06 |
|           3 | independent   |               0 |  0           |
|           3 | kcf           |           10889 |  1.7645e+06  |
|           5 | centralized   |           16324 |  7.0286e+06  |
|           5 | decentralized |           37931 |  6.06888e+06 |
|           5 | independent   |               0 |  0           |
|           5 | kcf           |           37931 |  6.15966e+06 |
|           8 | centralized   |           26494 |  1.14009e+07 |
|           8 | decentralized |          114976 |  1.83977e+07 |
|           8 | independent   |               0 |  0           |
|           8 | kcf           |          114976 |  1.8621e+07  |
|          10 | centralized   |           33923 |  1.43917e+07 |
|          10 | decentralized |          188153 |  2.96746e+07 |
|          10 | independent   |               0 |  0           |
|          10 | kcf           |          188153 |  3.03872e+07 |

### broadcast rate: error against communication cost (means)

| condition   | strategy           |   rmse_mean |   messages_sent |       bytes_sent |
|:------------|:-------------------|------------:|----------------:|-----------------:|
| default     | centralized        |        3.05 |         9592.55 |      3.85624e+06 |
| default     | decentralized      |        3.47 |        10890.1  |      1.71237e+06 |
| default     | decentralized_p0.5 |        3.47 |         3359.6  | 519686           |
| default     | decentralized_p1   |        3.44 |         2418.65 | 370094           |
| default     | decentralized_p2   |        3.63 |         1947.65 | 295473           |
| default     | decentralized_p5   |        3.67 |         1667.35 | 251532           |
| default     | independent        |        5.23 |            0    |      0           |
| teamsize8   | centralized        |        2.07 |        26494.3  |      1.14009e+07 |
| teamsize8   | decentralized      |        2.33 |       114976    |      1.83977e+07 |
| teamsize8   | decentralized_p0.5 |        2.34 |        34605.6  |      5.41552e+06 |
| teamsize8   | decentralized_p1   |        2.34 |        24561.5  |      3.79764e+06 |
| teamsize8   | decentralized_p2   |        2.4  |        19543.8  |      2.98602e+06 |
| teamsize8   | decentralized_p5   |        2.49 |        16520.9  |      2.49991e+06 |
| teamsize8   | independent        |        5.14 |            0    |      0           |

### gating sensitivity (decentralised; rates among scored gate decisions, means over 20 seeds)

|   confirm |   gate_prob |   rmse_mean |   gate_false_reset_rate |   gate_missed_small_rate |   gate_false_outlier_rate |
|----------:|------------:|------------:|------------------------:|-------------------------:|--------------------------:|
|         1 |       0.5   |       3.702 |                   0.552 |                    0     |                     0.552 |
|         1 |       0.8   |       3.665 |                   0.275 |                    0     |                     0.275 |
|         1 |       0.9   |       3.63  |                   0.135 |                    0     |                     0.135 |
|         1 |       0.95  |       3.52  |                   0.061 |                    0     |                     0.061 |
|         1 |       0.99  |       3.508 |                   0.011 |                    0     |                     0.011 |
|         1 |       0.999 |       3.45  |                   0.002 |                    0     |                     0.002 |
|         1 |       1     |       3.45  |                   0     |                    0     |                     0     |
|         3 |       0.5   |       3.885 |                   0.074 |                    0     |                     0.503 |
|         3 |       0.8   |       3.856 |                   0.017 |                    0     |                     0.225 |
|         3 |       0.9   |       3.794 |                   0.006 |                    0.009 |                     0.116 |
|         3 |       0.95  |       3.574 |                   0.001 |                    0.04  |                     0.054 |
|         3 |       0.99  |       3.47  |                   0     |                    0.5   |                     0.011 |
|         3 |       0.999 |       3.434 |                   0     |                    0.5   |                     0.001 |
|         3 |       1     |       3.455 |                   0     |                    0.5   |                     0     |

### adversarial: honest robots' RMSE (m) with one compromised robot (20 seeds)

| condition       |   centralized |   decentralized |   decentralized_defence |   independent |
|:----------------|--------------:|----------------:|------------------------:|--------------:|
| clean_4         |          2.68 |            3.33 |                    3.24 |          5.25 |
| spoof_4         |          2.72 |            7.05 |                    5.98 |          5.24 |
| clean_6         |          2.32 |            2.56 |                    2.66 |          5.38 |
| spoof_6         |          2.53 |            7.16 |                    5.47 |          5.31 |
| spoof_6_range10 |          2.53 |            7.01 |                    5.36 |          5.31 |

### adversarial: harm of the attack, paired with the same robots without it

| condition       | strategy              | attack - clean   |
|:----------------|:----------------------|:-----------------|
| spoof_4         | centralized           | +0.04 ± 0.32     |
| spoof_4         | decentralized         | +3.72 ± 0.80*    |
| spoof_4         | decentralized_defence | +2.74 ± 0.74*    |
| spoof_6         | centralized           | +0.21 ± 0.44     |
| spoof_6         | decentralized         | +4.61 ± 0.73*    |
| spoof_6         | decentralized_defence | +2.80 ± 0.73*    |
| spoof_6_range10 | centralized           | +0.21 ± 0.44     |
| spoof_6_range10 | decentralized         | +4.46 ± 0.74*    |
| spoof_6_range10 | decentralized_defence | +2.70 ± 0.87*    |

### headline: rmse_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|------:|:--------------|-----------------------:|
| default      |          5.06 | +1.42 ± 0.23*        |          3.19 | -0.45 ± 0.17*        |                       3.64 | +0.00 ± 0.25                      |  3.8  | +0.16 ± 0.15* |                   3.64 |
| server_crash |          5.06 | +1.42 ± 0.23*        |          4.68 | +1.04 ± 0.26*        |                       4.73 | +1.09 ± 0.26*                     |  3.8  | +0.16 ± 0.15* |                   3.64 |
| teleport     |          6.03 | +0.59 ± 0.19*        |          5.44 | -0.00 ± 0.27         |                       5.11 | -0.33 ± 0.13*                     |  5.79 | +0.35 ± 0.24* |                   5.44 |

### headline: reloc_err_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|------:|:--------------|-----------------------:|
| default      |          3.78 | +1.31 ± 0.18*        |          1.97 | -0.50 ± 0.12*        |                       2.33 | -0.14 ± 0.17                      |  2.69 | +0.22 ± 0.11* |                   2.47 |
| server_crash |          3.78 | +1.31 ± 0.18*        |          3.43 | +0.96 ± 0.19*        |                       3.5  | +1.03 ± 0.18*                     |  2.69 | +0.22 ± 0.11* |                   2.47 |
| teleport     |          5.35 | +0.51 ± 0.21*        |          4.7  | -0.14 ± 0.31         |                       4.41 | -0.43 ± 0.14*                     |  5.22 | +0.38 ± 0.27* |                   4.84 |

### headline: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |    KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|-------:|:--------------|-----------------------:|
| default      |        nan    | +nan ± 0.00          |         nan   | +nan ± 0.00          |                     nan    | +nan ± 0.00                       | nan    | +nan ± 0.00   |                 nan    |
| server_crash |          3.69 | +1.45 ± 0.24*        |           3.6 | +1.36 ± 0.27*        |                       3.62 | +1.37 ± 0.27*                     |   2.47 | +0.23 ± 0.16* |                   2.24 |
| teleport     |        nan    | +nan ± 0.00          |         nan   | +nan ± 0.00          |                     nan    | +nan ± 0.00                       | nan    | +nan ± 0.00   |                 nan    |

### los: rmse_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          5.08 | +1.34 ± 0.28*        |          3.34 | -0.40 ± 0.22*        |                   3.74 |
| server_crash_los |          5.08 | +1.34 ± 0.28*        |          4.75 | +1.00 ± 0.59*        |                   3.74 |

### los: reloc_err_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          3.77 | +1.04 ± 0.25*        |          2.24 | -0.50 ± 0.19*        |                   2.74 |
| server_crash_los |          3.77 | +1.04 ± 0.25*        |          3.51 | +0.78 ± 0.39*        |                   2.74 |

### los: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |        nan    | +nan ± 0.00          |         nan   | +nan ± 0.00          |                 nan    |
| server_crash_los |          3.52 | +1.31 ± 0.42*        |           3.5 | +1.29 ± 0.53*        |                   2.21 |

### multitarget: rmse_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          5.12 | +1.18 ± 0.43*        |          3.24 | -0.70 ± 0.34*        |                   3.94 |
|           3 |          5.07 | +1.13 ± 0.29*        |          3.62 | -0.32 ± 0.12*        |                   3.94 |

### multitarget: reloc_err_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          3.91 | +1.06 ± 0.26*        |          2.14 | -0.71 ± 0.24*        |                   2.85 |
|           3 |          3.68 | +1.16 ± 0.22*        |          2.1  | -0.41 ± 0.08*        |                   2.51 |

### calibration (consistent filter: median 1.39, mean 2, 95% share within 5.99)

| strategy          |   nees_mean |   nees_median |   nees_frac_in_95 |   mix_cov_pred |   mix_cov_obs |   mix_ece |   mix_logscore |
|:------------------|------------:|--------------:|------------------:|---------------:|--------------:|----------:|---------------:|
| independent       |        7.23 |          1.12 |              0.83 |           0.88 |          0.83 |      0.12 |          -2.63 |
| centralized       |        4.13 |          0.48 |              0.95 |           0.93 |          0.95 |      0.07 |          -2.16 |
| centralized_clear |        5.89 |          0.5  |              0.92 |           0.93 |          0.92 |      0.08 |          -2.06 |
| kcf               |      152.17 |          1.8  |              0.78 |           0.77 |          0.78 |      0.2  |          -2.58 |
| decentralized     |       16.33 |          1.21 |              0.77 |           0.8  |          0.77 |      0.15 |          -1.78 |

### ablation: RMSE (m) by scenario

| variant                 |   default |   large_team |   frequent_moves |   harsh_comms |   teleport |
|:------------------------|----------:|-------------:|-----------------:|--------------:|-----------:|
| absence_clear           |      3.93 |         2.68 |             4.13 |          4.02 |       5.53 |
| absence_mass            |      3.51 |         2.33 |             3.88 |          3.86 |       6.35 |
| centralized             |      3.05 |         2.07 |             3.33 |          3.31 |       6.03 |
| centralized_clear       |      3.59 |         2.33 |             3.66 |          3.65 |       5.38 |
| ci                      |      3.58 |         2.64 |             3.91 |          3.75 |       5.76 |
| full                    |      3.47 |         2.33 |             3.9  |          3.71 |       5.76 |
| hard_gate               |      3.39 |         2.4  |             3.96 |          3.71 |       5.76 |
| independent             |      5.23 |         5.14 |             5.09 |          5.23 |       6.44 |
| kcf                     |      3.64 |         2.37 |             3.98 |          4.06 |       6.46 |
| literal_icf             |      3.43 |         2.32 |             3.93 |          3.71 |       5.76 |
| no_absence              |      3.77 |         2.43 |             3.98 |          3.95 |       6.03 |
| no_trust                |      3.64 |         2.48 |             3.97 |          3.89 |       5.76 |
| no_trust_no_absence     |      3.83 |         2.51 |             4.02 |          4.02 |       6.03 |
| no_velocity_correlation |      3.49 |         2.34 |             3.9  |          3.83 |       5.75 |
| no_velocity_fix         |      3.53 |         2.4  |             3.88 |          3.9  |       5.75 |
