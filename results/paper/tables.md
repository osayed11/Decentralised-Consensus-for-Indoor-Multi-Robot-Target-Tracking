### range: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|------:|:--------------|-----------------------:|
|           4 |          5.23 | +1.45 ± 0.35*        |          3.05 | -0.73 ± 0.29*        |  3.95 | +0.17 ± 0.09* |                   3.78 |
|           6 |          5.23 | +1.79 ± 0.40*        |          3.05 | -0.39 ± 0.21*        |  3.64 | +0.20 ± 0.22  |                   3.44 |
|           8 |          5.23 | +2.08 ± 0.47*        |          3.05 | -0.09 ± 0.07*        |  3.28 | +0.13 ± 0.10* |                   3.15 |
|          10 |          5.23 | +2.12 ± 0.46*        |          3.05 | -0.05 ± 0.06         |  3.2  | +0.09 ± 0.10  |                   3.1  |
|          15 |          5.23 | +2.13 ± 0.46*        |          3.05 | -0.05 ± 0.08         |  3.14 | +0.04 ± 0.10  |                   3.1  |

### teamsize: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   KCF | KCF - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|------:|:-------------|-----------------------:|
|           3 |          5.23 | +1.79 ± 0.40*        |          3.05 | -0.39 ± 0.21*        |  3.64 | +0.20 ± 0.22 |                   3.44 |
|           5 |          4.99 | +2.31 ± 0.46*        |          2.08 | -0.60 ± 0.34*        |  2.75 | +0.07 ± 0.19 |                   2.68 |
|           8 |          5.14 | +2.72 ± 0.47*        |          2.07 | -0.35 ± 0.25*        |  2.37 | -0.05 ± 0.18 |                   2.42 |
|          10 |          5.32 | +3.04 ± 0.51*        |          2.16 | -0.13 ± 0.24         |  2.43 | +0.14 ± 0.26 |                   2.29 |

### loss: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|         0   |          5.23 | +1.79 ± 0.40*        |          3.05 | -0.39 ± 0.21*        |                   3.44 |
|         0.1 |          5.23 | +1.82 ± 0.39*        |          3.31 | -0.09 ± 0.34         |                   3.4  |
|         0.2 |          5.23 | +1.84 ± 0.39*        |          3.29 | -0.10 ± 0.32         |                   3.39 |
|         0.4 |          5.23 | +1.91 ± 0.40*        |          3.33 | +0.02 ± 0.33         |                   3.31 |
|         0.6 |          5.23 | +1.83 ± 0.39*        |          3.35 | -0.04 ± 0.25         |                   3.4  |

### carryspeed: RMSE (m), paired difference from ours (* = significant)

| condition   |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| 0.6         |          5.19 | +1.39 ± 0.41*        |          3.64 | -0.16 ± 0.21         |                   3.8  |
| 1.2         |          5.23 | +1.79 ± 0.40*        |          3.05 | -0.39 ± 0.21*        |                   3.44 |
| 2.4         |          5.51 | +1.29 ± 0.39*        |          3.51 | -0.71 ± 0.31*        |                   4.22 |
| teleport    |          6.44 | +0.69 ± 0.30*        |          6.03 | +0.28 ± 0.61         |                   5.75 |

### team size: communication cost per run (mean)

|   condition | strategy      |   messages_sent |   bytes_sent |
|------------:|:--------------|----------------:|-------------:|
|           3 | centralized   |            9593 |  3.85624e+06 |
|           3 | decentralized |           10890 |  1.71114e+06 |
|           3 | independent   |               0 |  0           |
|           3 | kcf           |           10889 |  1.7645e+06  |
|           5 | centralized   |           16324 |  7.0286e+06  |
|           5 | decentralized |           37931 |  6.07532e+06 |
|           5 | independent   |               0 |  0           |
|           5 | kcf           |           37931 |  6.15966e+06 |
|           8 | centralized   |           26494 |  1.14009e+07 |
|           8 | decentralized |          114976 |  1.83707e+07 |
|           8 | independent   |               0 |  0           |
|           8 | kcf           |          114976 |  1.8621e+07  |
|          10 | centralized   |           33923 |  1.43917e+07 |
|          10 | decentralized |          188153 |  2.97159e+07 |
|          10 | independent   |               0 |  0           |
|          10 | kcf           |          188153 |  3.03872e+07 |

### broadcast rate: error against communication cost (means)

| condition   | strategy           |   rmse_mean |   messages_sent |       bytes_sent |
|:------------|:-------------------|------------:|----------------:|-----------------:|
| default     | centralized        |        3.05 |         9592.55 |      3.85624e+06 |
| default     | decentralized      |        3.44 |        10890.1  |      1.71114e+06 |
| default     | decentralized_p0.5 |        3.52 |         3360.25 | 518964           |
| default     | decentralized_p1   |        3.44 |         2418.6  | 370977           |
| default     | decentralized_p2   |        3.65 |         1947.7  | 296447           |
| default     | decentralized_p5   |        3.7  |         1667.7  | 252404           |
| default     | independent        |        5.23 |            0    |      0           |
| teamsize8   | centralized        |        2.07 |        26494.3  |      1.14009e+07 |
| teamsize8   | decentralized      |        2.42 |       114976    |      1.83707e+07 |
| teamsize8   | decentralized_p0.5 |        2.31 |        34597.3  |      5.44963e+06 |
| teamsize8   | decentralized_p1   |        2.3  |        24554.8  |      3.8257e+06  |
| teamsize8   | decentralized_p2   |        2.43 |        19542.7  |      3.01144e+06 |
| teamsize8   | decentralized_p5   |        2.54 |        16517.9  |      2.52356e+06 |
| teamsize8   | independent        |        5.14 |            0    |      0           |

### gating sensitivity (decentralised; rates among scored gate decisions, means over 20 seeds)

|   confirm |   gate_prob |   rmse_mean |   gate_false_reset_rate |   gate_missed_small_rate |   gate_false_outlier_rate |
|----------:|------------:|------------:|------------------------:|-------------------------:|--------------------------:|
|         1 |       0.5   |       3.927 |                   0.512 |                    0     |                     0.512 |
|         1 |       0.8   |       4.071 |                   0.221 |                    0     |                     0.221 |
|         1 |       0.9   |       3.879 |                   0.121 |                    0     |                     0.121 |
|         1 |       0.95  |       3.681 |                   0.064 |                    0     |                     0.064 |
|         1 |       0.99  |       3.495 |                   0.011 |                    0     |                     0.011 |
|         1 |       0.999 |       3.417 |                   0.002 |                    0     |                     0.002 |
|         1 |       1     |       3.467 |                   0     |                    0     |                     0     |
|         3 |       0.5   |       4.115 |                   0.062 |                    0     |                     0.477 |
|         3 |       0.8   |       3.984 |                   0.009 |                    0     |                     0.195 |
|         3 |       0.9   |       3.591 |                   0.004 |                    0     |                     0.102 |
|         3 |       0.95  |       3.519 |                   0.001 |                    0.014 |                     0.05  |
|         3 |       0.99  |       3.439 |                   0     |                    0.167 |                     0.01  |
|         3 |       0.999 |       3.446 |                   0     |                    0.5   |                     0.001 |
|         3 |       1     |       3.471 |                   0     |                    0.5   |                     0     |

### adversarial: honest robots' RMSE (m) with one compromised robot (20 seeds)

| condition       |   centralized |   decentralized |   decentralized_open |   independent |
|:----------------|--------------:|----------------:|---------------------:|--------------:|
| clean_4         |          2.68 |            3.24 |                 3.33 |          5.25 |
| spoof_4         |          2.72 |            5.98 |                 7.05 |          5.24 |
| clean_6         |          2.32 |            2.66 |                 2.56 |          5.38 |
| spoof_6         |          2.53 |            5.47 |                 7.16 |          5.31 |
| spoof_6_range10 |          2.53 |            5.36 |                 7.01 |          5.31 |

### adversarial: harm of the attack, paired with the same robots without it

| condition       | strategy           | attack - clean   |
|:----------------|:-------------------|:-----------------|
| spoof_4         | centralized        | +0.04 ± 0.32     |
| spoof_4         | decentralized_open | +3.72 ± 0.80*    |
| spoof_4         | decentralized      | +2.74 ± 0.74*    |
| spoof_6         | centralized        | +0.21 ± 0.44     |
| spoof_6         | decentralized_open | +4.61 ± 0.73*    |
| spoof_6         | decentralized      | +2.80 ± 0.73*    |
| spoof_6_range10 | centralized        | +0.21 ± 0.44     |
| spoof_6_range10 | decentralized_open | +4.46 ± 0.74*    |
| spoof_6_range10 | decentralized      | +2.70 ± 0.87*    |

### headline: rmse_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|------:|:--------------|-----------------------:|
| default      |          5.06 | +1.44 ± 0.23*        |          3.19 | -0.43 ± 0.18*        |                       3.64 | +0.02 ± 0.24                      |  3.8  | +0.18 ± 0.15* |                   3.62 |
| server_crash |          5.06 | +1.44 ± 0.23*        |          4.68 | +1.06 ± 0.26*        |                       4.73 | +1.11 ± 0.25*                     |  3.8  | +0.18 ± 0.15* |                   3.62 |
| teleport     |          6.03 | +0.63 ± 0.19*        |          5.44 | +0.03 ± 0.27         |                       5.11 | -0.29 ± 0.11*                     |  5.79 | +0.38 ± 0.25* |                   5.41 |

### headline: reloc_err_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|------:|:--------------|-----------------------:|
| default      |          3.78 | +1.31 ± 0.18*        |          1.97 | -0.50 ± 0.13*        |                       2.33 | -0.14 ± 0.17                      |  2.69 | +0.22 ± 0.10* |                   2.47 |
| server_crash |          3.78 | +1.31 ± 0.18*        |          3.43 | +0.96 ± 0.19*        |                       3.5  | +1.03 ± 0.18*                     |  2.69 | +0.22 ± 0.10* |                   2.47 |
| teleport     |          5.35 | +0.53 ± 0.22*        |          4.7  | -0.12 ± 0.31         |                       4.41 | -0.41 ± 0.13*                     |  5.22 | +0.40 ± 0.27* |                   4.82 |

### headline: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |    KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|-------:|:--------------|-----------------------:|
| default      |        nan    | +nan ± 0.00          |         nan   | +nan ± 0.00          |                     nan    | +nan ± 0.00                       | nan    | +nan ± 0.00   |                 nan    |
| server_crash |          3.69 | +1.45 ± 0.24*        |           3.6 | +1.36 ± 0.27*        |                       3.62 | +1.37 ± 0.26*                     |   2.47 | +0.23 ± 0.15* |                   2.24 |
| teleport     |        nan    | +nan ± 0.00          |         nan   | +nan ± 0.00          |                     nan    | +nan ± 0.00                       | nan    | +nan ± 0.00   |                 nan    |

### los: rmse_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          5.08 | +1.35 ± 0.29*        |          3.34 | -0.39 ± 0.22*        |                   3.73 |
| server_crash_los |          5.08 | +1.35 ± 0.29*        |          4.75 | +1.01 ± 0.59*        |                   3.73 |

### los: reloc_err_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          3.77 | +1.06 ± 0.26*        |          2.24 | -0.48 ± 0.19*        |                   2.72 |
| server_crash_los |          3.77 | +1.06 ± 0.26*        |          3.51 | +0.80 ± 0.40*        |                   2.72 |

### los: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |        nan    | +nan ± 0.00          |         nan   | +nan ± 0.00          |                 nan    |
| server_crash_los |          3.52 | +1.33 ± 0.43*        |           3.5 | +1.30 ± 0.54*        |                   2.19 |

### multitarget: rmse_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          5.12 | +1.20 ± 0.46*        |          3.24 | -0.68 ± 0.35*        |                   3.92 |
|           3 |          5.07 | +1.15 ± 0.29*        |          3.62 | -0.29 ± 0.13*        |                   3.91 |

### multitarget: reloc_err_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          3.91 | +1.09 ± 0.26*        |          2.14 | -0.68 ± 0.24*        |                   2.82 |
|           3 |          3.68 | +1.18 ± 0.22*        |          2.1  | -0.40 ± 0.08*        |                   2.5  |

### calibration (consistent filter: median 1.39, mean 2, 95% share within 5.99)

| strategy          |   nees_mean |   nees_median |   nees_frac_in_95 |   mix_cov_pred |   mix_cov_obs |   mix_ece |   mix_logscore |
|:------------------|------------:|--------------:|------------------:|---------------:|--------------:|----------:|---------------:|
| independent       |        7.23 |          1.12 |              0.83 |           0.88 |          0.83 |      0.12 |          -2.63 |
| centralized       |        4.13 |          0.48 |              0.95 |           0.93 |          0.95 |      0.07 |          -2.16 |
| centralized_clear |        5.89 |          0.5  |              0.92 |           0.93 |          0.92 |      0.08 |          -2.06 |
| kcf               |      152.17 |          1.8  |              0.78 |           0.77 |          0.78 |      0.2  |          -2.58 |
| decentralized     |       15.31 |          1.06 |              0.79 |           0.8  |          0.79 |      0.14 |          -1.73 |

### ablation: RMSE (m) by scenario

| variant                 |   default |   large_team |   frequent_moves |   harsh_comms |   teleport |
|:------------------------|----------:|-------------:|-----------------:|--------------:|-----------:|
| absence_clear           |      3.94 |         2.7  |             4.07 |          4.02 |       5.53 |
| absence_mass            |      3.44 |         2.36 |             3.9  |          3.85 |       6.35 |
| centralized             |      3.05 |         2.07 |             3.33 |          3.31 |       6.03 |
| centralized_clear       |      3.59 |         2.33 |             3.66 |          3.65 |       5.38 |
| ci                      |      3.43 |         2.54 |             3.88 |          3.75 |       5.75 |
| full                    |      3.44 |         2.42 |             3.92 |          3.7  |       5.75 |
| hard_gate               |      3.41 |         2.39 |             3.9  |          3.7  |       5.75 |
| independent             |      5.23 |         5.14 |             5.09 |          5.23 |       6.44 |
| kcf                     |      3.64 |         2.37 |             3.98 |          4.06 |       6.46 |
| literal_icf             |      3.47 |         2.31 |             3.91 |          3.7  |       5.75 |
| no_absence              |      3.75 |         2.45 |             3.96 |          3.94 |       6.05 |
| no_defence              |      3.47 |         2.33 |             3.9  |          3.71 |       5.76 |
| no_trust                |      3.59 |         2.51 |             4.01 |          3.84 |       5.75 |
| no_trust_no_absence     |      3.8  |         2.58 |             4.03 |          3.98 |       6.05 |
| no_velocity_correlation |      3.51 |         2.21 |             3.87 |          3.81 |       5.75 |
| no_velocity_fix         |      3.54 |         2.42 |             3.85 |          3.89 |       5.76 |
