# Calibration of the decentralised estimate: what we observed and what we changed

Notes for the report. Normalised estimation error (NEES) is d' P^-1 d, the squared error divided by the covariance the filter states. A consistent filter has mean 2, median 1.39, and 95% of steps below 5.99.

## 1. Observation

With the original method (50 seeds, default scenario) the decentralised estimate was overconfident, more so than the independent or centralised ones:

| | median | mean | steps within 95% bound |
|---|---|---|---|
| independent | 1.12 | 7.2 | 83% |
| centralised | 0.48 | 4.2 | 95% |
| decentralised (before) | 1.74 | 23.5 | 74% |

The same centralised filter was also better than ours with a fast-moving carried target (0.86 m better at 2.4 m/s).

## 2. Diagnosis

A step-level diagnostic (4 seeds, before any change) separated two things.

**A heavy tail.** About 20% of steps had NEES above 20, and they made up about 94% of the summed NEES. The median step was fine. These are steps where the target has been carried away unseen while the estimate still states a small covariance.

**A tracking problem while the target is carried and seen.** Not a tail effect, and not present in the independent filter:

| steps | strategy | error (m) | stated std (m) | mean NEES |
|---|---|---|---|---|
| carried, robot sees it | independent | 0.27 | 0.17 | 3.7 |
| carried, robot sees it | decentralised | 0.40 | 0.14 | 10.7 |
| carried, robot does not see it, newest information under 1 s old | independent | 0.37 | 0.32 | 2.1 |
| carried, robot does not see it, newest information under 1 s old | decentralised | 0.55 | 0.17 | 14.8 |
| resting, robot sees it | both | 0.10 | 0.11 | 1.1 |

So fusing with neighbours made the carried-target estimate worse and more confident than a robot working alone.

**Ruled out.** The fusion engine (information-weighted consensus against covariance intersection), the trust weights and the sharing of empty checks all left the stated covariance unchanged (std about 0.55 m 5 to 15 s after the last sighting in every variant). The cause was not in the fusion rule.

**Cause.** After each consensus step the shared estimator replaced the position and covariance from outside and set the correlation between position and velocity to zero. A Kalman filter learns velocity from position corrections through that correlation, so a robot that was only hearing about the target never learnt its velocity. It lagged a carried target while reporting the tight covariance of the fused position. Neighbours' sightings were also used as if current although they were one step old.

## 3. Changes

1. **Keep the position-velocity correlation** (`keep_velocity_correlation`, in `EstimatorConfig`, default on). When the position is corrected from outside, the velocity is conditioned on the new position marginal, so it moves with the correction. This is in the shared estimator, so the centralised strategy gets it too.
2. **Advance neighbours' sightings** (`advance_sightings`, default on). A received sighting is moved forward by the velocity (the sender's if sent, otherwise mine) over its delay.
3. **Adopt a better-informed neighbour's velocity** (`share_velocity`, default on). If a neighbour saw the target more recently than my own filter, take its velocity and move probability.

## 4. Effect (before and after, our method)

Each change was tested alone first (16 seeds, default scenario):

| change | RMSE diff | NEES mean |
|---|---|---|
| neighbour's velocity alone | -0.002 ± 0.004 | 16.8 to 16.6 |
| + advanced sightings | -0.042 ± 0.048 | 16.8 to 16.1 |
| + velocity correlation | -0.072 ± 0.078 | 16.8 to 9.7 |

So the velocity correlation does most of the work. Full rerun, 50 seeds (calibration) and 20 seeds (others):

| | before | after | consistent |
|---|---|---|---|
| median NEES | 1.74 | 1.21 | 1.39 |
| mean NEES | 23.5 | 16.3 | 2 |
| steps within the 95% bound | 74% | 77% | 95% |
| default RMSE (m) | 3.70 | 3.64 | |
| gap to centralised at 2.4 m/s (m) | 0.86 | 0.57 | |

Ablation, 20 seeds, default scenario: RMSE 3.47 with all three changes, 3.49 with only the velocity correlation off, 3.53 with all three off. In a 16-seed check at 2.4 m/s the mean NEES fell from 32 to 15.

Current code (the `defence` option on by default, rerun on the same seeds): median NEES 1.06, mean 15.3, 79% within the 95% bound, default RMSE 3.62, gap to centralised at 2.4 m/s 0.71 m; ablation RMSE 3.44 with all three changes, 3.51 with only the velocity correlation off, 3.54 with all three off.

## 5. What remains

- The median is now consistent, but the mean (15.3 in the current code) and the 95% share (79%) are not.
- **The remaining tail is not a bug.** The target rests for about 60 s on average, the estimate becomes tight, then it is carried away unseen. The truth is a mixture ("still here" or "far away"), and a single Gaussian covariance cannot express it: it either stays tight and is badly wrong on the rare move, or is wide enough for the rare move and underconfident the rest of the time. Neighbours' empty checks and sightings correct it once someone looks, but not before.
- The centralised filter is still better with the server up (0.45 ± 0.17 m at the default), and the gap at 1.2 and 2.4 m/s is still significant.

## 6. The mixture hypothesis (the larger change)

Each belief now carries `p_stay`, the probability that the target has not been moved since the belief's last sighting; otherwise it is anywhere in the area. It decays at the move rate (exp(-dt / mean rest)), a sighting resets it to 1, a neighbour's empty check lowers it (the same Bayes rule as the truncation), fusion averages it over the priors used (1 if a fresh sighting is fused), and messages carry it. The estimate is then a mixture, which gives a calibration check that the Gaussian-only normalised error cannot: the predicted probability that the truth is inside the 95% ellipse against how often it was (`mix_cov_pred`, `mix_cov_obs`), the gap over bins (`mix_ece`) and the log-score of the truth (`mix_logscore`).

50 seeds, default scenario and sweeps pooled:

| | cov pred | cov obs | binned gap | log-score |
|---|---|---|---|---|
| independent | 0.88 | 0.83 | 0.12 | -2.63 |
| centralised | 0.93 | 0.95 | 0.07 | -2.16 |
| KCF | 0.77 | 0.78 | 0.20 | -2.58 |
| decentralised | 0.80 | 0.77 | 0.15 | -1.78 |

So on average the decentralised estimate is nearly calibrated once the move probability is counted, and it has the best log-score, but the binned gap is larger than centralised (overconfident when `p_stay` is high, underconfident in the middle).

Two things went wrong on the way and should be reported:
- Feeding `p_stay` back into the empty-check rule made accuracy worse (default RMSE 3.64 to 3.89, because repeated checks of the same area on successive steps compounded and cleared estimates early). The rule is back to using the age of the last sighting; `p_stay` is only reported.
- A log-score of minus infinity appeared when the filter claimed certainty and the target had just been moved; `p_stay` is capped at 0.99 in the log-score only.

The simulator draws the rest time uniformly between 30 and 90 s, but the estimator assumes an exponential one, so the move hazard has the wrong shape: part of the remaining binned gap.

## 7. Options considered for the tail

- A particle filter (a full multi-hypothesis posterior). Not done: it needs a way to fuse particle sets across robots. The explicit hypothesis weight in section 6 is the part we built.
- Inflating the covariance with the move probability for the time since last seen. Cheap, but the size of the inflation is a tuning choice and would cost accuracy elsewhere.
- Reporting the median and the 95% share as the measure of typical calibration, and the mean as the effect of unseen relocations.
