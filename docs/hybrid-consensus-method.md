# Hybrid Consensus for Multi-Robot Target Tracking

Method description for the decentralised approach as implemented in `sim/consensus.py` and `DecentralizedConsensusStrategy` (`sim/strategies.py`): the problem setting, what each robot holds, the per-step update, the design choices, and how the method is evaluated.

## 1. Overview

A team of robots patrols a known indoor map and tracks a target that a person occasionally picks up, carries to a new room and puts down. Robots see the target only within a short sensor range and talk only to robots within radio range, so at any moment most robots cannot see the target and the communication network changes as they move.

The method combines information-weighted consensus with a layer that handles the target being moved:

- **Engine: information-weighted consensus on priors and measurements.** Robots average their estimates in information form with their radio neighbours (Metropolis weights), and every fresh sighting is added exactly once by each robot that hears it. Averaging can never count shared information twice, and a sighting is never counted more than once, so no team size is needed and a robot with no neighbours behaves exactly like an independent robot. This is the one-round-per-step, time-varying-network form of the Information-weighted Consensus Filter (ICF) and of hybrid consensus on measurements and information.
- **Relocation-aware layer (the "hybrid" part).** Plain consensus assumes every robot is estimating the same thing. After the target is carried away, robots with old estimates would pull the team back to the old position. Each robot therefore weighs each neighbour's estimate by the probability that it still describes the target now, and treats a neighbour's empty check as negative information about where the target is not.

## 2. Problem setting

| Element | Model |
|---|---|
| Map | Known 2D occupancy grid (20 m × 14 m, rooms, corridor, doors) |
| Target | Rests for a random time (30–90 s), then is carried along a collision-free path at walking speed (1.2 m/s, twice the robots' top speed) to a uniformly random reachable spot (a teleporting target is also supported) |
| Robots | Patrol randomly; noisy position sightings (σ = 0.3 m) within 3 m; no missed detections |
| Communication | Symmetric links between robots within 6 m; optional packet loss; graph rebuilt every step |
| Failures | Robots (and, for the centralised method, the server) can fail during a run |

## 3. What each robot holds

For each target, a robot keeps:

- a **resting/carried estimate** (Interacting Multiple Model filter): position and velocity under each of two modes, plus the probability that the target is being carried (`p_moving`); the blended position and covariance are the robot's belief;
- the time of the **last real sighting** behind that estimate (`last_seen`);
- its **last empty check**: when it was made and the disk found empty.

The local filter, outlier gate (three consecutive outliers before a reset) and no-sighting rule are identical in all three strategies, so differences come only from how information is shared.

## 4. Per-step update

Each step, each robot:

1. **Uses neighbours' empty checks as negative information.** A check (disk centre, radius, time) newer than the robot's own last sighting is used once. The estimate is conditioned on the target lying outside the disk and moment-matched, so it moves out of the disk and widens. It is cleared instead when the target has more likely been moved elsewhere: with the trust weight's move model (still in place with probability q = exp(-age / T_rest), else anywhere in the area A), the probability that the estimate still describes the target is q·s / (q·s + (1-q)(1 - disk/A)), where s is the estimate's mass outside the disk; below 0.5 it is cleared.
2. **Runs the local filter** on its own sighting (or no-sighting rule), giving its prior and, if accepted, its fresh sighting.
3. **Predicts neighbours' messages to now.** A neighbour's prior is dropped if the robot's own empty check contradicts it; a neighbour's sighting has its noise inflated by the target's possible motion since it was made.
4. **Relocation-aware weights.** The reference is the item resting on the newest sighting. Sightings are gated against it. Each prior gets a trust weight

   π = q·N(d) / (q·N(d) + (1-q)/|A|), q = exp(-(t_ref - t_prior) / T_rest),

   where N(d) is the Gaussian density of the disagreement with the reference. Priors with π below `trust_floor` (0.01) are dropped; if that drops the robot's own prior, it has reset to its neighbours' information.
5. **Fuses** in information form: the trust-weighted Metropolis average of the priors (weights renormalised) plus every kept sighting added once,

   Y = Σ_j a_j P_j⁻¹ + Σ_s R_s⁻¹, y = Σ_j a_j P_j⁻¹ μ_j + Σ_s R_s⁻¹ z_s.

6. **Broadcasts** its fused estimate **without its own fresh sighting**, and that sighting separately (each receiver adds it once, so information moves one hop per step with no double counting), or its empty check if its estimate is cleared.

### Equations

**Metropolis weights** need only the robot's own degree and each neighbour's, and stay valid when the network changes every step:

w_ij = 1 / (1 + max(d_i, d_j)), w_ii = 1 - Σ_j w_ij.

**Hard-gate variant.** Replacing π by 1 if the χ² distance of the disagreement is within γ = -2 ln(1-p) (p = 0.99, γ ≈ 9.21) and 0 otherwise.

**Empty-check truncation.** For a Gaussian N(μ, P) and an empty disk D, the survival mass s = P(x ∉ D) and the mean and covariance of the Gaussian conditioned on x ∉ D are estimated from a fixed set of samples, so results are deterministic and paired across runs.

## 5. Design choices

- **Average priors, add sightings once.** The literal single-round ICF scales sightings by the team size N, which overcounts when information has not reached everyone and needs N after failures. Adding each sighting once and averaging only the priors avoids both. (The literal version is kept as an ablation.)
- **Forward the fused estimate without the robot's own sighting.** A robot that has just learned something from a neighbour would otherwise have nothing new to send, and information would move one hop per two steps.
- **Relocation handled before fusion.** Consensus assumes a single target state. Deciding which estimates take part keeps the engine unchanged and makes the layer's contribution measurable by switching it off.
- **Soft trust weights.** The weight uses what is known about the target (how often it is moved, that it lands anywhere): an old estimate is trusted less than a recent one at the same distance, which a fixed gate cannot express.
- **Empty checks as negative information, not as deletion.** "Not in the kitchen" must never outrank a neighbour's genuine sighting elsewhere. Deleting any estimate near the checked disk wrongly discards recent estimates of a carried target that happen to pass through it; truncating and clearing only when a move is likely keeps them.
- **Shared estimator for all methods.** Differences come only from the sharing.

## 6. Options (ablations)

| Option | Values | Meaning |
|---|---|---|
| `engine` | `icf_ms` (default), `icf`, `ci` | literal single-round ICF; covariance intersection of posteriors |
| `weighting` | `soft` (default), `hard`, `none` | χ² gate; plain consensus |
| `share_absence` | true (default) | false: ignore neighbours' empty checks |
| `absence_update` | `truncate` (default), `clear` | clear = forget the estimate if its mean is in the disk |
| `absence_keep` | `mixture` (default), `mass` | when truncation clears instead |
| `trust_floor` | 0.01 | priors trusted less than this are dropped |

## 7. Behaviour under disruption

| Disruption | Effect |
|---|---|
| Packet loss | Fewer contributions arrive; Metropolis weights use the messages actually received. |
| Robot failure | Neighbours lose one source of information; no single point of failure. |
| Server failure | There is no server; accuracy is unchanged (see results). |
| Network partition | Each group fuses separately and merges when the groups reconnect. |
| Robot with stale information | Its old estimate gets a low trust weight against newer ones. |
| Target carried out of view | Estimates lose weight with time; the first new sighting becomes the reference and spreads one hop per step. |

## 8. Evaluation

Every comparison is paired by seed (the same seed gives the same target moves in every method), reported as the mean difference with a 95% confidence interval.

| Experiment | Script | Conditions |
|---|---|---|
| Headline comparison | `run_paper_experiments.py` (`headline`) | default, server crash at 100 s, teleporting target; 50 seeds |
| Communication range | `range` | 4, 6, 8, 10, 15 m |
| Team size and cost | `teamsize` | 3, 5, 8, 10 robots; messages and bytes |
| Packet loss | `loss` | 0, 0.1, 0.2, 0.4, 0.6 |
| Line of sight | `los` | walls block sensing |
| Multiple targets | `multitarget` | 2, 3 targets |
| Error around a server crash | `series` | team error per second |
| Ablations and robustness | `run_consensus_ablation.py` | five ablation scenarios; server crash, 60 s outage, two robot failures |

Metrics: whole-run RMSE; error around moves (from the start of each carry to 30 s after put-down), time until any / every robot is within 1 m after a move, and the share of moves every robot relocalised; failure impact (error after a failure); messages and bytes; and calibration (normalised estimation error, consistent value 2, 95% share within 5.99).

`make_figures.py` writes the figures and tables from the result files.

## 9. Results

Full tables: `results/paper/tables.md`; figures: `results/paper/figures/`. RMSE is in metres; "diff" is the paired difference from the decentralised method (mean ± 95% CI over seeds, * = significant).

| Finding | Evidence |
|---|---|
| Sharing helps a lot | Independent is worse than decentralised in every scenario: +1.36 ± 0.22 (default, 50 seeds), up to +3.08 ± 0.49 with 10 robots. |
| Matches centralised with the server up | Default: centralised is 0.06 ± 0.24 better, not significant. Short range (4 m): not significant. Two or three targets: not significant. |
| Beats centralised once the range is long enough | At 8, 10 and 15 m the decentralised method is better by 0.39 ± 0.33, 0.43 ± 0.28 and 0.45 ± 0.26 (centralised does not depend on range). The cause is not established. |
| Survives a server crash | Server crash at 100 s, 50 seeds: whole-run RMSE 3.70 against 4.73 for centralised (diff 1.03 ± 0.25*); after the crash 2.30 against 3.62. Centralised falls to the level of the independent method. With line-of-sight sensing: 1.12 ± 0.51*. |
| Packet loss barely matters | 0 to 60% loss changes the RMSE by less than 0.1 m, because every robot rebroadcasts every step. |
| Scales in accuracy, not in messages | RMSE falls from 3.53 (3 robots) to 2.24 (10 robots). Messages per run: 188k against 34k for centralised at 10 robots (5.5x), 10.9k against 10.1k at 3 robots; bytes 28.4 MB against 14.2 MB. |
| Teleporting target is the exception | Centralised is better by 0.33 ± 0.12* (5.11 against 5.45); the old clear-on-empty-check rule was 0.22 better than the truncation rule there. |
| Ablations | Neighbours' empty checks are the most useful part (removing them: +0.06 to +0.28 in four scenarios, 0.28 with a teleporting target). Trust weights: small (about 0.1 to 0.2 m, significant only right after moves in some scenarios). Hard gate, literal ICF and covariance intersection: no measurable difference, except covariance intersection slightly worse after moves with 8 robots. |
| Calibration | The estimates are overconfident, the decentralised ones most: median normalised error 1.74 (consistent: 1.39), mean 23.5 (consistent: 2), 74% of steps within the 95% bound (independent 83%, centralised 94%). The tail is long after unseen moves. |

## 10. Implementation status

All components are implemented and tested (`tests/test_consensus.py`, `tests/test_metrics.py`). Dispatch selection (which robot is sent to a requested target) remains a placeholder and is not part of this method.

## 11. Limitations

- **Simplified world:** known map, perfect self-localisation, a sensor that never misses or reports false targets, and a uniformly random destination for the carried target.
- **Model knowledge:** the estimator and the trust weight assume the mean rest and walk times are known.
- **Trust:** the most recent sighting is taken as the reference, so a robot reporting a fabricated recent sighting could mislead its neighbours.
- **Calibration:** the decentralised estimate is overconfident in the tail after unseen moves (see results).
- **Communication:** decentralised sends more messages than the centralised method, and the cost grows with team size and range.

## References

To be checked before submission.

- Kamal, Farrell and Roy-Chowdhury (2013). Information weighted consensus filters and their application in distributed camera networks. *IEEE Transactions on Automatic Control*.
- Battistelli and Chisci (2014). Kullback-Leibler average, consensus on probability densities, and distributed state estimation with guaranteed stability. *Automatica*.
- Olfati-Saber (2007). Distributed Kalman filtering for sensor networks. *IEEE Conference on Decision and Control*.
- Xiao, Boyd and Lall (2005). A scheme for robust distributed sensor fusion based on average consensus. *Information Processing in Sensor Networks*.
- Julier and Uhlmann (1997). A non-divergent estimation algorithm in the presence of unknown correlations. *American Control Conference*.
- Blom and Bar-Shalom (1988). The interacting multiple model algorithm for systems with Markovian switching coefficients. *IEEE Transactions on Automatic Control*.
- Singer (1970). Estimating optimal tracking filter performance for manned maneuvering targets. *IEEE Transactions on Aerospace and Electronic Systems*.
