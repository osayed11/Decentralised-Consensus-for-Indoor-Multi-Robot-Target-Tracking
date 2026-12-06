### range: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           4 |          5.23 | +1.34 ± 0.39*        |          3.59 | -0.29 ± 0.34         |                   3.89 |
|           6 |          5.23 | +1.69 ± 0.38*        |          3.59 | +0.06 ± 0.41         |                   3.53 |
|           8 |          5.23 | +2.02 ± 0.48*        |          3.59 | +0.39 ± 0.33*        |                   3.21 |
|          10 |          5.23 | +2.06 ± 0.46*        |          3.59 | +0.43 ± 0.28*        |                   3.17 |
|          15 |          5.23 | +2.08 ± 0.46*        |          3.59 | +0.45 ± 0.26*        |                   3.15 |

### teamsize: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           3 |          5.23 | +1.69 ± 0.38*        |          3.59 | +0.06 ± 0.41         |                   3.53 |
|           5 |          4.99 | +2.29 ± 0.47*        |          2.59 | -0.11 ± 0.16         |                   2.7  |
|           8 |          5.14 | +2.74 ± 0.46*        |          2.33 | -0.07 ± 0.16         |                   2.4  |
|          10 |          5.32 | +3.08 ± 0.49*        |          2.47 | +0.22 ± 0.35         |                   2.24 |

### loss: RMSE (m), paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|         0   |          5.23 | +1.69 ± 0.38*        |          3.59 | +0.06 ± 0.41         |                   3.53 |
|         0.1 |          5.23 | +1.65 ± 0.36*        |          3.59 | +0.01 ± 0.43         |                   3.58 |
|         0.2 |          5.23 | +1.72 ± 0.39*        |          3.57 | +0.07 ± 0.41         |                   3.5  |
|         0.4 |          5.23 | +1.70 ± 0.38*        |          3.61 | +0.08 ± 0.38         |                   3.53 |
|         0.6 |          5.23 | +1.72 ± 0.38*        |          3.65 | +0.13 ± 0.36         |                   3.51 |

### team size: communication cost per run (mean)

|   condition | strategy      |   messages_sent |   bytes_sent |
|------------:|:--------------|----------------:|-------------:|
|           3 | centralized   |           10076 |  3.82689e+06 |
|           3 | decentralized |           10890 |  1.61027e+06 |
|           3 | independent   |               0 |  0           |
|           5 | centralized   |           17057 |  6.96563e+06 |
|           5 | decentralized |           37931 |  5.75491e+06 |
|           5 | independent   |               0 |  0           |
|           8 | centralized   |           27396 |  1.12747e+07 |
|           8 | decentralized |          114976 |  1.73998e+07 |
|           8 | independent   |               0 |  0           |
|          10 | centralized   |           34410 |  1.42027e+07 |
|          10 | decentralized |          188153 |  2.84475e+07 |
|          10 | independent   |               0 |  0           |

### headline: rmse_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default      |          5.06 | +1.36 ± 0.22*        |          3.64 | -0.06 ± 0.24         |                   3.7  |
| server_crash |          5.06 | +1.36 ± 0.22*        |          4.73 | +1.03 ± 0.25*        |                   3.7  |
| teleport     |          6.03 | +0.59 ± 0.19*        |          5.11 | -0.33 ± 0.12*        |                   5.45 |

### headline: reloc_err_mean, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default      |          3.78 | +1.26 ± 0.17*        |          2.33 | -0.19 ± 0.16*        |                   2.53 |
| server_crash |          3.78 | +1.26 ± 0.17*        |          3.5  | +0.97 ± 0.18*        |                   2.53 |
| teleport     |          5.35 | +0.50 ± 0.22*        |          4.41 | -0.44 ± 0.13*        |                   4.85 |

### headline: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition    |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default      |        nan    | +nan ± 0.00          |        nan    | +nan ± 0.00          |                  nan   |
| server_crash |          3.69 | +1.39 ± 0.22*        |          3.62 | +1.32 ± 0.25*        |                    2.3 |
| teleport     |        nan    | +nan ± 0.00          |        nan    | +nan ± 0.00          |                  nan   |

### los: rmse_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          5.08 | +1.39 ± 0.24*        |          3.75 | +0.05 ± 0.25         |                   3.69 |
| server_crash_los |          5.08 | +1.39 ± 0.24*        |          4.81 | +1.12 ± 0.51*        |                   3.69 |

### los: reloc_err_mean, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |          3.77 | +0.99 ± 0.21*        |          2.52 | -0.26 ± 0.17*        |                   2.79 |
| server_crash_los |          3.77 | +0.99 ± 0.21*        |          3.57 | +0.78 ± 0.34*        |                   2.79 |

### los: coordinator_failure_err_after, paired difference from ours (* = significant)

| condition        |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|:-----------------|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
| default_los      |        nan    | +nan ± 0.00          |        nan    | +nan ± 0.00          |                 nan    |
| server_crash_los |          3.52 | +1.39 ± 0.32*        |          3.53 | +1.39 ± 0.43*        |                   2.14 |

### multitarget: rmse_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          5.12 | +1.23 ± 0.40*        |          3.76 | -0.13 ± 0.40         |                   3.9  |
|           3 |          5.07 | +1.11 ± 0.26*        |          3.93 | -0.03 ± 0.12         |                   3.96 |

### multitarget: reloc_err_mean, paired difference from ours (* = significant)

|   condition |   Independent | Independent - ours   |   Centralised | Centralised - ours   |   Decentralised (ours) |
|------------:|--------------:|:---------------------|--------------:|:---------------------|-----------------------:|
|           2 |          3.91 | +1.12 ± 0.28*        |          2.53 | -0.27 ± 0.30         |                   2.8  |
|           3 |          3.68 | +1.13 ± 0.18*        |          2.34 | -0.20 ± 0.12*        |                   2.54 |

### calibration (consistent filter: median 1.39, mean 2, 95% share within 5.99)

| strategy      |   nees_mean |   nees_median |   nees_frac_in_95 |
|:--------------|------------:|--------------:|------------------:|
| independent   |        7.23 |          1.12 |              0.83 |
| centralized   |        3.42 |          0.43 |              0.94 |
| decentralized |       23.54 |          1.74 |              0.74 |

### ablation: RMSE (m) by scenario

| variant             |   default |   large_team |   frequent_moves |   harsh_comms |   teleport |
|:--------------------|----------:|-------------:|-----------------:|--------------:|-----------:|
| absence_clear       |      3.91 |         2.82 |             4.13 |          4.06 |       5.53 |
| absence_mass        |      3.43 |         2.5  |             3.85 |          3.98 |       6.34 |
| centralized         |      3.59 |         2.33 |             3.66 |          3.65 |       5.38 |
| ci                  |      3.55 |         2.53 |             3.89 |          3.91 |       5.74 |
| full                |      3.53 |         2.4  |             3.88 |          3.9  |       5.75 |
| hard_gate           |      3.45 |         2.33 |             3.89 |          3.85 |       5.75 |
| independent         |      5.23 |         5.14 |             5.09 |          5.23 |       6.44 |
| literal_icf         |      3.53 |         2.38 |             3.89 |          3.9  |       5.75 |
| no_absence          |      3.75 |         2.47 |             3.94 |          3.99 |       6.03 |
| no_trust            |      3.72 |         2.62 |             3.97 |          4.03 |       5.75 |
| no_trust_no_absence |      3.86 |         2.6  |             4.02 |          4.13 |       6.03 |
