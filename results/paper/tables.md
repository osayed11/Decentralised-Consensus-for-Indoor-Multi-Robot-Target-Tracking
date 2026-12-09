### range: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|------:|:--------------|-----------------------:|
|           4 |          5.23 | +1.34 ± 0.39*        |          3.07 | -0.81 ± 0.33*        |  3.99 | +0.10 ± 0.17  |                   3.89 |
|           6 |          5.23 | +1.69 ± 0.38*        |          3.07 | -0.46 ± 0.28*        |  3.73 | +0.20 ± 0.21  |                   3.53 |
|           8 |          5.23 | +2.02 ± 0.48*        |          3.07 | -0.13 ± 0.14         |  3.39 | +0.18 ± 0.13* |                   3.21 |
|          10 |          5.23 | +2.06 ± 0.46*        |          3.07 | -0.09 ± 0.11         |  3.3  | +0.14 ± 0.11* |                   3.17 |
|          15 |          5.23 | +2.08 ± 0.46*        |          3.07 | -0.08 ± 0.10         |  3.28 | +0.13 ± 0.10* |                   3.15 |

### teamsize: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|------:|:--------------|-----------------------:|
|           3 |          5.23 | +1.69 ± 0.38*        |          3.07 | -0.46 ± 0.28*        |  3.73 | +0.20 ± 0.21  |                   3.53 |
|           5 |          4.99 | +2.29 ± 0.47*        |          2.09 | -0.61 ± 0.36*        |  2.82 | +0.12 ± 0.19  |                   2.7  |
|           8 |          5.14 | +2.74 ± 0.46*        |          2.07 | -0.33 ± 0.14*        |  2.5  | +0.10 ± 0.14  |                   2.4  |
|          10 |          5.32 | +3.08 ± 0.49*        |          2.15 | -0.09 ± 0.29         |  2.61 | +0.37 ± 0.24* |                   2.24 |

### loss: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|         0   |          5.23 | +1.69 ± 0.38*        |          3.07 | -0.46 ± 0.28*        |                   3.53 |
|         0.1 |          5.23 | +1.65 ± 0.36*        |          3.34 | -0.24 ± 0.38         |                   3.58 |
|         0.2 |          5.23 | +1.72 ± 0.39*        |          3.29 | -0.21 ± 0.32         |                   3.5  |
|         0.4 |          5.23 | +1.70 ± 0.38*        |          3.34 | -0.19 ± 0.28         |                   3.53 |
|         0.6 |          5.23 | +1.72 ± 0.38*        |          3.35 | -0.16 ± 0.27         |                   3.51 |

### carryspeed: RMSE (m), paired difference from ours (* = significant)

| condition   |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| 0.6         |          5.19 | +1.43 ± 0.39*        |          3.73 | -0.03 ± 0.32         |                   3.76 |
| 1.2         |          5.23 | +1.69 ± 0.38*        |          3.07 | -0.46 ± 0.28*        |                   3.53 |
| 2.4         |          5.51 | +1.11 ± 0.44*        |          3.53 | -0.86 ± 0.46*        |                   4.39 |
| teleport    |          6.44 | +0.69 ± 0.29*        |          6.03 | +0.28 ± 0.62         |                   5.75 |

### team size: communication cost per run (mean)

|   condition | strategy      |   messages_sent |   bytes_sent |
|------------:|:--------------|----------------:|-------------:|
|           3 | centralized   |            9616 |  3.80132e+06 |
|           3 | decentralized |           10890 |  1.61027e+06 |
|           3 | independent   |               0 |  0           |
|           3 | kcf           |           10889 |  1.67701e+06 |
|           5 | centralized   |           16332 |  6.924e+06   |
|           5 | decentralized |           37931 |  5.75491e+06 |
|           5 | independent   |               0 |  0           |
|           5 | kcf           |           37931 |  5.85653e+06 |
|           8 | centralized   |           26561 |  1.12364e+07 |
|           8 | decentralized |          114976 |  1.73998e+07 |
|           8 | independent   |               0 |  0           |
|           8 | kcf           |          114976 |  1.7701e+07  |
|          10 | centralized   |           33905 |  1.41749e+07 |
|          10 | decentralized |          188153 |  2.84475e+07 |
|          10 | independent   |               0 |  0           |
|          10 | kcf           |          188153 |  2.88692e+07 |

### broadcast rate: error against communication cost (means)

| condition   | strategy           |   rmse_mean |   messages_sent |       bytes_sent |
|:------------|:-------------------|------------:|----------------:|-----------------:|
| default     | centralized        |        3.07 |         9616.4  |      3.80132e+06 |
| default     | decentralized      |        3.53 |        10890.1  |      1.61027e+06 |
| default     | decentralized_p0.5 |        3.5  |         3354.85 | 491130           |
| default     | decentralized_p1   |        3.55 |         2412.45 | 349502           |
| default     | decentralized_p2   |        3.74 |         1939.8  | 278431           |
| default     | decentralized_p5   |        3.78 |         1659.4  | 236936           |
| default     | independent        |        5.23 |            0    |      0           |
| teamsize8   | centralized        |        2.07 |        26561.2  |      1.12364e+07 |
| teamsize8   | decentralized      |        2.4  |       114976    |      1.73998e+07 |
| teamsize8   | decentralized_p0.5 |        2.54 |        34538.8  |      5.10459e+06 |
| teamsize8   | decentralized_p1   |        2.49 |        24479.9  |      3.58196e+06 |
| teamsize8   | decentralized_p2   |        2.46 |        19454.3  |      2.81854e+06 |
| teamsize8   | decentralized_p5   |        2.62 |        16429    |      2.35443e+06 |
| teamsize8   | independent        |        5.14 |            0    |      0           |

### headline: rmse_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|------:|:--------------|-----------------------:|
| default      |          5.06 | +1.36 ± 0.22*        |          3.2  | -0.50 ± 0.19*        |                       3.64 | -0.06 ± 0.24                      |  3.83 | +0.12 ± 0.15  |                   3.7  |
| server_crash |          5.06 | +1.36 ± 0.22*        |          4.66 | +0.95 ± 0.26*        |                       4.73 | +1.03 ± 0.25*                     |  3.83 | +0.12 ± 0.15  |                   3.7  |
| teleport     |          6.03 | +0.59 ± 0.19*        |          5.44 | -0.01 ± 0.27         |                       5.11 | -0.33 ± 0.12*                     |  5.8  | +0.36 ± 0.25* |                   5.45 |

### headline: reloc_err_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |   KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|------:|:--------------|-----------------------:|
| default      |          3.78 | +1.26 ± 0.17*        |          1.99 | -0.54 ± 0.13*        |                       2.33 | -0.19 ± 0.16*                     |  2.72 | +0.20 ± 0.12* |                   2.53 |
| server_crash |          3.78 | +1.26 ± 0.17*        |          3.43 | +0.90 ± 0.19*        |                       3.5  | +0.97 ± 0.18*                     |  2.72 | +0.20 ± 0.12* |                   2.53 |
| teleport     |          5.35 | +0.50 ± 0.22*        |          4.7  | -0.15 ± 0.31         |                       4.41 | -0.44 ± 0.13*                     |  5.23 | +0.38 ± 0.27* |                   4.85 |

### headline: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Centralised (clear rule) | Centralised (clear rule) - ours   |    KCF | KCF - ours    |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|---------------------------:|:----------------------------------|-------:|:--------------|-----------------------:|
| default      |        nan    | +nan ± 0.00          |        nan    | +nan ± 0.00          |                     nan    | +nan ± 0.00                       | nan    | +nan ± 0.00   |                  nan   |
| server_crash |          3.69 | +1.39 ± 0.22*        |          3.58 | +1.28 ± 0.26*        |                       3.62 | +1.32 ± 0.25*                     |   2.48 | +0.18 ± 0.13* |                    2.3 |
| teleport     |        nan    | +nan ± 0.00          |        nan    | +nan ± 0.00          |                     nan    | +nan ± 0.00                       | nan    | +nan ± 0.00   |                  nan   |

### los: rmse_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          5.08 | +1.39 ± 0.24*        |          3.33 | -0.36 ± 0.16*        |                   3.69 |
| server_crash_los |          5.08 | +1.39 ± 0.24*        |          4.75 | +1.05 ± 0.54*        |                   3.69 |

### los: reloc_err_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          3.77 | +0.99 ± 0.21*        |          2.24 | -0.54 ± 0.20*        |                   2.79 |
| server_crash_los |          3.77 | +0.99 ± 0.21*        |          3.52 | +0.73 ± 0.37*        |                   2.79 |

### los: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |        nan    | +nan ± 0.00          |         nan   | +nan ± 0.00          |                 nan    |
| server_crash_los |          3.52 | +1.39 ± 0.32*        |           3.5 | +1.36 ± 0.48*        |                   2.14 |

### multitarget: rmse_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          5.12 | +1.23 ± 0.40*        |          3.27 | -0.63 ± 0.32*        |                   3.9  |
|           3 |          5.07 | +1.11 ± 0.26*        |          3.63 | -0.32 ± 0.12*        |                   3.96 |

### multitarget: reloc_err_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          3.91 | +1.12 ± 0.28*        |          2.17 | -0.62 ± 0.23*        |                   2.8  |
|           3 |          3.68 | +1.13 ± 0.18*        |          2.11 | -0.43 ± 0.12*        |                   2.54 |

### calibration (consistent filter: median 1.39, mean 2, 95% share within 5.99)

| strategy          |   nees_mean |   nees_median |   nees_frac_in_95 |
|:------------------|------------:|--------------:|------------------:|
| independent       |        7.23 |          1.12 |              0.83 |
| centralized       |        4.18 |          0.48 |              0.95 |
| centralized_clear |        5.89 |          0.5  |              0.92 |
| kcf               |      195.16 |          2.56 |              0.71 |
| decentralized     |       23.54 |          1.74 |              0.74 |

### ablation: RMSE (m) by scenario

| variant             |   default |   large_team |   frequent_moves |   harsh_comms |   teleport |
|:--------------------|----------:|-------------:|-----------------:|--------------:|-----------:|
| absence_clear       |      3.91 |         2.82 |             4.13 |          4.06 |       5.53 |
| absence_mass        |      3.43 |         2.5  |             3.85 |          3.98 |       6.34 |
| centralized         |      3.07 |         2.07 |             3.35 |          3.32 |       6.03 |
| centralized_clear   |      3.59 |         2.33 |             3.66 |          3.65 |       5.38 |
| ci                  |      3.55 |         2.53 |             3.89 |          3.91 |       5.74 |
| full                |      3.53 |         2.4  |             3.88 |          3.9  |       5.75 |
| hard_gate           |      3.45 |         2.33 |             3.89 |          3.85 |       5.75 |
| independent         |      5.23 |         5.14 |             5.09 |          5.23 |       6.44 |
| kcf                 |      3.73 |         2.5  |             4.01 |          4.1  |       6.46 |
| literal_icf         |      3.53 |         2.38 |             3.89 |          3.9  |       5.75 |
| no_absence          |      3.75 |         2.47 |             3.94 |          3.99 |       6.03 |
| no_trust            |      3.72 |         2.62 |             3.97 |          4.03 |       5.75 |
| no_trust_no_absence |      3.86 |         2.6  |             4.02 |          4.13 |       6.03 |
