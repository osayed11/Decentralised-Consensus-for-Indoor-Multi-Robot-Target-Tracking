# Centralised tracking experiments

We ran 640 distinct 300 s simulations with three robots and one carried target. Queries were disabled. All runs used the paper configuration, including the centralised truncated absence update. The default gate used p = 0.99 and three consecutive outliers. The run includes the local same-step gate logging fix on commit 4169f75.

## Normal operation and coordinator failure

| Condition | Seeds | RMSE in m [95% CI] | Team localised | Time if successful (s) | Valid beliefs | Messages / robot / s | Bytes / robot / s |
|---|---:|---:|---:|---:|---:|---:|---:|
| independent / baseline | 50 | 5.06 [4.72, 5.40] | 47/50 | 102.0 | 63.9% | 0.00 | 0 |
| centralized / baseline | 50 | 3.19 [2.76, 3.62] | 50/50 | 26.7 | 86.8% | 10.90 | 4214 |
| decentralized / baseline | 50 | 3.64 [3.23, 4.05] | 50/50 | 30.5 | 83.8% | 12.20 | 1909 |
| centralized / crash | 50 | 4.68 [4.23, 5.12] | 50/50 | 27.2 | 82.5% | 4.65 | 1342 |
| centralized / outage | 20 | 3.38 [2.80, 3.96] | 20/20 | 26.8 | 86.6% | 8.79 | 3256 |

Team localisation requires all three evaluated position errors to be at most 1 m at the same instant. Missing beliefs are scored at the building centre and can meet that threshold by chance. The time column includes successful trials only. Communication totals include infrastructure traffic divided by three robots and 300 seconds.

## Matched differences

Negative differences favour the first condition. Values are mean differences in RMSE in metres with pointwise 95% paired t intervals.

- Centralised minus decentralized under normal operation was -0.45 [-0.62, -0.28].
- Centralised minus independent under normal operation was -1.87 [-2.16, -1.58].
- Centralised with crash minus decentralised baseline over 300 s was 1.04 [0.77, 1.31].
- Centralised crash minus healthy server over 0–300 s was 1.49 [1.17, 1.80].
- Centralised crash minus healthy server over 100–300 s was 2.26 [1.82, 2.70].
- Centralised with outage minus decentralised baseline over 300 s was -0.09 [-0.30, 0.11].
- Centralised outage minus healthy server over 0–300 s was 0.33 [0.12, 0.54].
- Centralised outage minus healthy server over 100–160 s was 1.32 [0.76, 1.88].
- Centralised outage minus healthy server over 160–300 s was 0.35 [0.02, 0.68].

The permanent crash begins at 100 s. The temporary outage lasts from 100 to 160 s. Independent and decentralised tracking do not use the server, so their matched healthy runs serve as controls. Pre-failure RMSE matched across centralised conditions for every seed.

## Packet loss

| Loss | Centralised RMSE (m) | Decentralised RMSE (m) | Centralised minus decentralised (m) | Centralised minus 0% loss (m) |
|---|---:|---:|---:|---:|
| 0% | 3.05 [2.46, 3.65] | 3.47 [2.90, 4.04] | -0.42 [-0.66, -0.18] | 0.00 [0.00, 0.00] |
| 10% | 3.31 [2.70, 3.92] | 3.40 [2.85, 3.95] | -0.09 [-0.45, 0.28] | 0.26 [0.00, 0.52] |
| 20% | 3.29 [2.67, 3.91] | 3.40 [2.84, 3.95] | -0.10 [-0.45, 0.25] | 0.24 [0.02, 0.46] |
| 40% | 3.33 [2.76, 3.91] | 3.31 [2.78, 3.84] | 0.02 [-0.33, 0.38] | 0.28 [0.08, 0.49] |
| 60% | 3.35 [2.77, 3.93] | 3.40 [2.85, 3.95] | -0.05 [-0.31, 0.22] | 0.30 [0.11, 0.50] |

The communication-free control averaged 5.23 [4.77, 5.68] m across the same 20 seeds. Each eligible link transmission is subject to loss.

## Coordinator gating

| p | Confirm | RMSE (m) | False resets / good priors | Accepted / short confident errors | Accepted / large confident errors |
|---:|---:|---:|---:|---:|---:|
| 0.5 | 1 | 3.23 [2.64, 3.82] | 11486/22018 | No eligible decisions | No eligible decisions |
| 0.8 | 1 | 3.20 [2.60, 3.80] | 4620/22027 | No eligible decisions | No eligible decisions |
| 0.9 | 1 | 3.10 [2.54, 3.67] | 2172/22023 | No eligible decisions | No eligible decisions |
| 0.95 | 1 | 3.06 [2.50, 3.63] | 984/22029 | No eligible decisions | No eligible decisions |
| 0.99 | 1 | 3.03 [2.43, 3.62] | 152/22057 | No eligible decisions | No eligible decisions |
| 0.999 | 1 | 3.05 [2.45, 3.65] | 13/22106 | No eligible decisions | No eligible decisions |
| 0.9999 | 1 | 3.05 [2.45, 3.65] | 0/22113 | No eligible decisions | No eligible decisions |
| 0.5 | 3 | 3.35 [2.76, 3.94] | 1454/22013 | No eligible decisions | No eligible decisions |
| 0.8 | 3 | 3.17 [2.59, 3.75] | 107/22090 | No eligible decisions | No eligible decisions |
| 0.9 | 3 | 3.09 [2.50, 3.68] | 24/22104 | No eligible decisions | No eligible decisions |
| 0.95 | 3 | 3.08 [2.48, 3.69] | 4/22107 | No eligible decisions | No eligible decisions |
| 0.99 | 3 | 3.05 [2.46, 3.65] | 1/22110 | No eligible decisions | No eligible decisions |
| 0.999 | 3 | 3.05 [2.46, 3.65] | 0/22113 | No eligible decisions | No eligible decisions |
| 0.9999 | 3 | 3.05 [2.45, 3.65] | 0/22113 | No eligible decisions | No eligible decisions |

Counts pool coordinator decisions over seeds, excluding local robot decisions. A good prior has error at most 1 m. A confident prior has standard deviation at most 0.5 m. Short errors are 1.5 to below 3 m and large errors are at least 3 m. Acceptance of a sighting in either group is the simulator’s missed-relocation proxy. Sparse or absent denominators limit interpretation. The gate sweep changes both local and coordinator settings.

## Reproduction

From the repository root run python -B results/central_study_4169f75/run.py and then python -B results/central_study_4169f75/analyse.py. The runner resumes from runs.jsonl. Use a fresh output folder for a new run. The manifest contains configurations and source hashes. Seeds start at zero. Baseline seeds 0–19 also provide the zero-loss and default-gate controls. Intervals for continuous means use Student’s t across seeds. Search success uses Wilson intervals. Intervals are pointwise without multiplicity correction. The summary CSV uses non-missing seed values and reports each sample count. Gate counts here are pooled, whereas server rate means in the summary weight eligible seeds equally.

## Supplementary controlled gate check

Because eligible confident errors were rare in the moving-target runs, a separate diagnostic tested sudden jumps. A single observer supplies 30 stationary sightings spaced 0.1 s apart with 0.3 m Gaussian noise. Each saved coordinator state receives one more noisy sighting after a 0, 2 or 4 m displacement. The same 20 noise sequences are reused for all 14 gate settings. These 840 paired probes are separate from the 640 full simulations.

At p = 0.99, both confirmation settings accepted all 20 stationary probes and flagged all 20 jumps at each distance. Confirming one outlier reset immediately on all jumps. Confirming three reset on none of the first jumps. This check measures the first response only. It cannot establish recovery time or the missed-relocation rate during continuous motion.

The exact local changes are in gate_logging.patch. Apply it on a clean checkout of the recorded commit before reproducing the runs. Run challenge.py for the supplementary diagnostic and plot.py to regenerate the analysis and figures. The checkpoint runs.jsonl uses Python NaN for unavailable rates. Use trials.csv for portable tabular data.
