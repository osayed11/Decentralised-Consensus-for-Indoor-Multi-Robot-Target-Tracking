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

**Comparator.** The centralised baseline uses the same empty-check rule (truncation) as the decentralised method, so the two differ only in architecture. The team's original centralised rule (clear the estimate on any empty check) is reported separately as "centralised (clear rule)". An earlier version of this section compared against the clear rule only; that comparison favoured the decentralised method and its long-range "advantage" came from the empty-check rule, not from decentralisation (at 15 m: centralised with no empty checks 3.17, decentralised 3.15; decentralised with the clear rule 3.57, centralised 3.59).

| Finding | Evidence |
|---|---|
| Sharing helps a lot | Independent is worse than decentralised in every scenario: +1.36 ± 0.22* (default, 50 seeds), up to +3.08 ± 0.49* with 10 robots. |
| Centralised is better while the server is up | Default (50 seeds): centralised 3.20 against 3.70, diff -0.50 ± 0.19*. At 4 m range -0.81 ± 0.33*, at 6 m -0.46 ± 0.28*; the gap closes at 8 m and beyond (-0.13 ± 0.14, not significant). Two and three targets: -0.63 ± 0.32* and -0.32 ± 0.12*. Against the original clear rule the methods tie (-0.06 ± 0.24). |
| Survives a server crash | Server crash at 100 s, 50 seeds: whole-run RMSE 3.70 against 4.66 for centralised (+0.95 ± 0.26*; 4.73, +1.03 ± 0.25* for the clear rule). After the crash 2.30 against 3.58. Centralised falls to the level of the independent method (3.69). With line-of-sight sensing: +1.05 ± 0.54*. Robot crashes (2 of 5 at 100 s): centralised stays better (-0.51 ± 0.29*). Server outage (60 s): no significant difference from centralised (-0.15 ± 0.23). |
| Packet loss | 0 to 60% loss changes our RMSE by less than 0.1 m (every robot rebroadcasts every step); centralised moves from 3.07 to 3.35, so the gap narrows from -0.46 to -0.16 (not significant). |
| Scales in accuracy, not in messages | RMSE falls from 3.53 (3 robots) to 2.24 (10 robots), against 3.07 and 2.15 for centralised (the gap is not significant at 10 robots). Messages per run at 10 robots: 188k against 34k (5.5x). |
| Message rate can be cut | Sending estimates every 1 s (sightings still immediate) gives RMSE 3.55 against 3.53 with 2.4k messages per run instead of 10.9k, fewer than centralised (9.6k). With 8 robots, a 2 s period gives 2.46 against 2.40 with 19.5k messages instead of 115k (centralised: 26.6k). |
| Carried-target speed | At 0.6 m/s the methods tie (-0.03 ± 0.32); at 1.2 m/s centralised is better by 0.46 ± 0.28*; at 2.4 m/s by 0.86 ± 0.46* (our error grows to 4.39); with a teleporting target the two are not distinguishable (+0.28 ± 0.62). With teleport, the clear rule is 0.33 ± 0.12* better than ours (5.11 against 5.45). |
| KCF baseline | A Kalman-consensus filter with the same communication is not significantly worse in whole-run RMSE (diff +0.12 ± 0.15 default, +0.20 ± 0.21 at 3 robots; significant only at 8 m and above, +0.13 to +0.18). Our method relocalises every robot faster after a move (time until all within 1 m 22.6 s against 27.1 s; found in all robots on 72% of moves against 66%) and is far better calibrated: KCF mean normalised error 195 against 23.5 (consistent: 2). |
| Ablations (20 seeds, default scenario) | Neighbours' empty checks: removing them costs +0.22 (3.75 against 3.53). Replacing truncation by the clear rule: +0.38. Trust weights: +0.19 (no_trust 3.72). Hard gate (3.45), literal ICF (3.53) and covariance intersection (3.55): no measurable difference. |
| Calibration | Independent: median normalised error 1.12, mean 7.2, 83% within the 95% bound. Centralised: 0.48, 4.2, 95%. Decentralised: 1.74, 23.5, 74% (consistent filter: 1.39, 2, 95%). Our estimate is overconfident, with a long tail after unseen moves. |

**What the evidence supports.** The contribution is robustness, not accuracy: with the server up, a well-configured centralised filter is as good as or better (0.5 m at the default range), and we do not beat it anywhere except when the server fails. Sharing, the trust weight and the empty-check rule each give measurable gains over independent search and over simpler variants, and the message cost can be cut by a factor of about 4 with no loss in accuracy. Not supported: a general accuracy advantage over centralised, or over KCF in whole-run RMSE.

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
