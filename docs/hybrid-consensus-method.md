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
| Headline comparison | `scripts/run_paper_experiments.py` (`headline`) | default, server crash at 100 s, teleporting target; 50 seeds |
| Communication range | `range` | 4, 6, 8, 10, 15 m |
| Team size and cost | `teamsize` | 3, 5, 8, 10 robots; messages and bytes |
| Packet loss | `loss` | 0, 0.1, 0.2, 0.4, 0.6 |
| Line of sight | `los` | walls block sensing |
| Multiple targets | `multitarget` | 2, 3 targets |
| Error around a server crash | `series` | team error per second |
| Ablations and robustness | `scripts/run_consensus_ablation.py` | five ablation scenarios; server crash, 60 s outage, two robot failures |

Metrics: whole-run RMSE; error around moves (from the start of each carry to 30 s after put-down), time until any / every robot is within 1 m after a move, and the share of moves every robot relocalised; failure impact (error after a failure); messages and bytes; and calibration (normalised estimation error, consistent value 2, 95% share within 5.99).

`scripts/make_figures.py` writes the figures and tables from the result files.

## 9. Results

Full tables: `results/paper/tables.md`; figures: `results/paper/figures/`. RMSE is in metres; "diff" is the paired difference from the decentralised method (mean ± 95% CI over seeds, * = significant).

**Comparator.** The centralised baseline uses the same empty-check rule (truncation) as the decentralised method, so the two differ only in architecture. The team's original centralised rule (clear the estimate on any empty check) is reported separately as "centralised (clear rule)". An earlier version of this section compared against the clear rule only; that comparison favoured the decentralised method and its long-range "advantage" came from the empty-check rule, not from decentralisation (at 15 m: centralised with no empty checks 3.17, decentralised 3.15; decentralised with the clear rule 3.57, centralised 3.59).

| Finding | Evidence |
|---|---|
| Sharing helps a lot | Independent is worse than decentralised in every scenario: +1.44 ± 0.23* (default, 50 seeds), up to +3.04 ± 0.51* with 10 robots. |
| Centralised is better while the server is up | Default (50 seeds): centralised 3.19 against 3.62, diff -0.43 ± 0.18*. By range: 4 m -0.73 ± 0.29*, 6 m -0.39 ± 0.21*, 8 m -0.09 ± 0.07*, 10 m -0.05 ± 0.06 and 15 m -0.05 ± 0.08 (not significant). Two and three targets: -0.68 ± 0.35* and -0.29 ± 0.13*. Against the original clear rule the methods tie (+0.02 ± 0.24). |
| Survives a server crash | Server crash at 100 s, 50 seeds: whole-run RMSE 3.62 against 4.68 for centralised (+1.06 ± 0.26*; 4.73, +1.11 ± 0.25* for the clear rule). After the crash 2.24 against 3.60: centralised falls to the independent level (3.69). With line-of-sight sensing: +1.01 ± 0.59*. Server outage (60 s, 20 seeds): no significant difference from centralised over the whole run (-0.06 ± 0.18), but we are better during the outage (+0.47 ± 0.31*). Robot crashes (2 of 5 at 100 s): centralised stays better (-0.46 ± 0.26*; after the crashes -0.33 ± 0.16*). |
| Packet loss | 0 to 60% loss leaves our RMSE between 3.31 and 3.44 (every robot rebroadcasts every step); centralised moves from 3.05 to 3.35, so the gap shrinks from -0.39 ± 0.21* to not significant from 10% loss onwards. |
| Scales in accuracy, not in messages | RMSE falls from 3.44 (3 robots) to 2.29 (10 robots), against 3.05 and 2.16 for centralised (gap not significant at 10 robots). Messages per run at 10 robots: 188k against 34k (5.5x). |
| Message rate can be cut | Sending estimates every 1 s (sightings still immediate) gives RMSE 3.44, the same as every step, with 2.4k messages per run instead of 10.9k, fewer than centralised (9.6k). A 2 s period is 3.65. |
| Carried-target speed | Gap to centralised: 0.6 m/s -0.16 ± 0.21 (not significant); 1.2 m/s -0.39 ± 0.21*; 2.4 m/s -0.71 ± 0.31* (ours 4.22). Teleporting target: +0.28 ± 0.61 (not distinguishable); there the clear rule is 0.29 ± 0.11* better than ours. |
| KCF baseline | A Kalman-consensus filter with the same communication is close: whole-run RMSE +0.18 ± 0.15* worse than ours at the default, not significant in most sweeps. Relocalisation after a move is similar (time until every robot is within 1 m: 24.5 s ours, 26.2 s KCF; found in all robots on 67% against 62% of moves). Its estimate is far worse calibrated: mean normalised error 152 against 15 (consistent: 2). |
| Ablations (20 seeds, default scenario) | Neighbours' empty checks: removing them costs +0.31 ± 0.25* (3.75 against 3.44). Replacing truncation by the clear rule: +0.50 ± 0.30*. Trust weights: +0.15 ± 0.24 (no_trust 3.59; not significant alone, +0.36 ± 0.26* together with the empty checks). Velocity handling (section 12): +0.10 ± 0.07* (3.54 with all three parts off), of which the velocity correlation is 0.07. Hard gate (3.41), literal ICF (3.47) and covariance intersection (3.43): no clear difference. Turning the defence off: +0.03 ± 0.05 (no cost to having it on). |
| Calibration | Median normalised error: independent 1.12, centralised 0.48, decentralised 1.06 (consistent: 1.39). Mean: 7.2, 4.1, 15.3 (consistent: 2). Share within the 95% bound: 83%, 95%, 79%. Read as a mixture (section 12) the decentralised estimate predicts 80% coverage and achieves 79%; its log-score is the best of all strategies (-1.73 against -2.16 centralised and -2.63 independent), but its binned calibration gap (0.14) is worse than centralised (0.07). |

**What the evidence supports.** The contribution is robustness, not accuracy: with the server up, a well-configured centralised filter is as good as or better (0.4 m at the default range), and we do not beat it anywhere except when the server fails (and at 10 m or longer range, with 10 or more robots or with a teleporting target the gap is small or not significant). Sharing, the trust weight and the empty-check rule each give measurable gains over independent search and over simpler variants, and the message cost can be cut by a factor of about 4 with no loss in accuracy. Not supported: a general accuracy advantage over centralised, or over KCF in whole-run RMSE.

## 10. Implementation status

All components are implemented and tested (`tests/test_consensus.py`, `tests/test_metrics.py`). Answering a query (which robots go to a requested target) is described in section 14 (`sim/dispatch_search.py`, `sim/dispatch_allocation.py`, `sim/dispatch.py`).

## 11. Limitations

- **Simplified world:** known map, perfect self-localisation, a sensor that never misses or reports false targets, and a uniformly random destination for the carried target.
- **Model knowledge:** the estimator and the trust weight assume the mean rest and walk times are known.
- **Trust:** the most recent sighting is taken as the reference, so a robot reporting a fabricated recent sighting misleads its neighbours (section 13: +3.7 m RMSE from one compromised robot without the defence; the `defence` option, on by default, removes only 30 to 40% of the harm).
- **Calibration:** the decentralised estimate is overconfident in the tail after unseen moves (see results).
- **Communication:** decentralised sends more messages than the centralised method, and the cost grows with team size and range.

## 12. Calibration: observation, diagnosis and changes

The full account is in `docs/calibration-findings.md`. In short:

- **Observation.** The decentralised estimate was overconfident (mean normalised error 23.5, median 1.74, 74% within the 95% bound).
- **Diagnosis.** (a) After each consensus step the position was replaced and its correlation with velocity set to zero, so a robot that only heard about a carried target never learnt its velocity and lagged it while stating a tight covariance. (b) Neighbours' sightings were one step old. (c) A heavy tail remains: the target rests, the estimate tightens, it is carried away unseen.
- **Changes.** `keep_velocity_correlation` (estimator), `advance_sightings` and `share_velocity` (strategy), all on by default; and a `p_stay` weight on every belief, the probability the target has not been moved since its last sighting. `p_stay` decays at the move rate, is reset by a sighting, falls with empty checks and is averaged in fusion. It is sent in messages.
- **Effect.** Median normalised error 1.74 to 1.21, mean 23.5 to 16.3, steps within the 95% bound 74% to 77%, default RMSE 3.70 to 3.64; gap to centralised at 2.4 m/s 0.86 to 0.57.
- **Mixture calibration.** With `p_stay` the estimate is a mixture (Gaussian with probability `p_stay`, else anywhere in the area). `mix_cov_pred` is the predicted probability that the truth lies inside the 95% ellipse and `mix_cov_obs` how often it did; `mix_ece` is the gap over bins; `mix_logscore` the mean log density of the truth.
- **Limitations.** The binned gap is still larger than centralised. The estimator assumes an exponential rest time while the simulator draws a uniform 30 to 90 s, so the move hazard is wrong in shape. An earlier version that fed `p_stay` back into the empty-check rule made accuracy worse (default RMSE 3.64 to 3.89, repeated checks compounded), so the rule still uses the age of the last sighting and `p_stay` is only reported.

## 13. Items from the project proposal

### Gating sensitivity (secondary metric)

Each innovation-gate decision is scored against the truth (`sim/metrics.py: gating_metrics`): a decision where the belief was right (error up to 1 m) that flagged an outlier is a *false outlier* (it is a *false reset* if it went on to reset); a decision where the belief was confidently wrong (error of 3 m or more while claiming a std of 0.5 m or less) that accepted the sighting as a measurement is a *missed relocation*; for short moves (1.5 to 3 m) the same count is `gate_missed_small_rate`. A belief that admits it is unsure is not counted: fusing a far sighting into it is correct.

Decentralised, 20 seeds, gate probability swept from 0.5 to 0.9999, with `confirm` (consecutive outliers before a reset) 1 or 3 (`results/paper/gating.csv`, figure `gating_tradeoff.png`):

| gate probability | false resets, confirm 1 | false resets, confirm 3 | missed short moves, confirm 3 | RMSE (m), confirm 3 |
|---|---|---|---|---|
| 0.5 | 0.51 | 0.062 | 0.00 | 4.12 |
| 0.9 | 0.121 | 0.004 | 0.00 | 3.59 |
| 0.95 | 0.064 | 0.001 | 0.014 | 3.52 |
| 0.99 | 0.011 | 0.000 | 0.17 | 3.44 |
| 0.9999 | 0.000 | 0.000 | 0.50 | 3.47 |

So there is a trade-off: loosening the gate gives false resets, tightening it makes short relocations vanish into the noise (17% missed at 0.99 and 50% from 0.999 upwards with `confirm` 3). Requiring three outliers in a row removes almost all false resets at every gate setting, at the price of a slower response to a genuine move; RMSE is best at a tight gate (0.99 to 0.999), so the default (0.99, confirm 3) is a reasonable point. No large relocation (3 m or more) was missed at any setting.

### Adversarial robot (the proposal's possible extension)

`n_spoofers` of the robots (the last ones) are compromised from `spoof_start` (60 s): every step they report the target at a fabricated position, a fixed spot 8 m from where it was, a relocation that never happened. The compromised robots are left out of the accuracy metrics; the control has the same robots with the attack never starting.

**The attack.** It is severe for the decentralised method and not for the centralised one (20 seeds, honest robots' RMSE, `results/paper/adversarial.csv`):

| | clean | attacked | harm (paired) |
|---|---|---|---|
| independent, 4 robots | 5.25 | 5.24 | none |
| centralised, 4 robots | 2.68 | 2.72 | +0.04 ± 0.32 |
| decentralised without the defence, 4 robots | 3.33 | 7.05 | +3.72 ± 0.80* |
| decentralised without the defence, 6 robots | 2.56 | 7.16 | +4.61 ± 0.73* |

A single compromised robot makes the decentralised method worse than not communicating at all. The reason is the design rule that the newest sighting is the reference: a robot that reports a fresh sighting every step is always the newest. The centralised server is not fooled because one global estimate, kept current by every honest robot, is what each claim is tested against. An oracle that simply ignores the compromised robot recovers the clean error (3.72 against 3.68 over 16 seeds), so all of the harm comes through its messages.

**The defence** (`defence: true`, the default; `defence: false` gives the undefended rows above). Each robot checks every neighbour's *own* sighting (a forwarded estimate is not held against the sender, since an honest relay may be passing on a lie):
1. it is further from me than anyone within communication range could sense (comm range plus sensor range);
2. it is far from my own sighting at the same time (there is one target), or lies where I could see and saw nothing;
3. it is further from my estimate than the target could have travelled since the estimate was last confirmed (`max_target_speed`).
A message that fails is ignored at once; a neighbour caught three times in 10 s, or accused by two other robots (each accuser broadcasts the neighbours it has caught itself, so one false accuser cannot isolate an honest robot), is ignored altogether. When several equally fresh claims conflict and I have nothing of my own to check them against, I take the one that continues my own track.

| | clean | attacked | harm | defence against none |
|---|---|---|---|---|
| 4 robots | 3.24 | 5.98 | +2.74 ± 0.74* | -1.07 ± 0.36* |
| 6 robots | 2.66 | 5.47 | +2.80 ± 0.73* | -1.69 ± 0.53* |
| 6 robots, range 10 m | | 5.36 | +2.70 ± 0.87* | -1.65 ± 0.60* |

The defence costs nothing without an attack (3.24 against 3.33 with 4 robots, 2.66 against 2.56 with 6) and removes 30 to 40% of the harm. It is not enough: the harm is still +2.7 m.

**Why it stops there.** A robot that has not seen the target for a while has nothing to check a claim against: the target may genuinely have moved, so a distant claim is neither provably false nor impossible. Only robots that look at the target, or at the fabricated spot, can catch the liar, and they catch it only after they get there. A fix needs a different kind of evidence (for example signed sightings, which this simulation does not model) or more redundancy than three or four robots offer. The defence also assumes the target moves continuously; it would reject a genuine teleport seen by a single robot while the others have recent estimates. Not modelled: a compromised robot that lies about being a witness, or that accuses honest robots in concert with others.

## 14. Answering a query: cooperative search

A query asks the team to bring a robot to a named target (within the success radius) before a timeout. `dispatch_mode` selects how the team answers:

| mode | who decides | what happens |
|---|---|---|
| `search` (default) | every robot, on local information | cooperative search, below |
| `strategy` | per strategy | centralised runs `hungarian`, decentralised runs `search`, independent runs `global` |
| `hungarian` | the server | optimal assignment of free robots to queried targets on the server's estimates (`scipy.optimize.linear_sum_assignment`); nothing is sent while the server is down |
| `central_greedy` | the server | as `hungarian`, nearest pair first |
| `auction` | the robots | contract net: the call for bids floods within `dispatch_hop_limit` hops, each hop losing packets at the configured rate; the best route among the bids received wins |
| `global` | an oracle | the original dispatcher: one robot chosen by `dispatch_policy` on its own belief, sent to the belief mean |

**The method** (`sim/dispatch_search.py`). Single-robot dispatch sends one robot to where the team believes the target is, and fails whenever that belief is wrong, typically after an unseen move. The search method instead turns the consensus belief into a search over the whole team:

1. **Join.** The query reaches one robot and floods through the network; every free robot that hears it joins.
2. **Where to look.** Each robot builds a weight map over 0.5 m cells. The weight is the consensus Gaussian, weighted by `p_stay`, plus a uniform "moved elsewhere" term weighted by `1 - p_stay` that grows with the time since the last sighting (the move hazard). Cells seen empty after the last sighting get zero weight.
3. **Shared empty map.** Each robot keeps, for each queried target, the last time it saw each cell empty, and the robots exchange these maps. Merging takes the element-wise maximum, which is commutative, idempotent and order-free (a state-based CRDT), so lost, late or repeated messages never corrupt it.
4. **Choosing a goal.** A robot picks the reachable cell that maximises the weight visible from it (line of sight) divided by the travel time. It broadcasts its goal as a claim; a cell claimed by a closer robot is dropped from its own map. It never returns to a goal it has already tried.
5. **Hand-off.** The first robot to see the target becomes the chaser and broadcasts `search_found` with a heartbeat time; the others relay the newest heartbeat they have heard and return to patrol. Success means the chaser reaches the success radius of the true target.
6. **Take-over.** A robot that has not heard the chaser's heartbeat for `found_ttl` (3 s) assumes the chaser is gone and resumes the search; its re-flooded query brings the others back, and the shared empty maps are kept, so the search starts where it left off. The next robot to see the target becomes the chaser. A robot that is merely out of range of the chaser also resumes; it drops out again as soon as it hears a fresh heartbeat.
7. **Several queries.** A free robot that hears more than one open query joins the one with the fewest searchers it has heard, so simultaneous queries share the team. A robot is in at most one search.

No robot needs the server, a global view or a fixed network: a robot with no neighbours still searches on its own map (the `solo` ablation).

**Evaluation** (`scripts/run_dispatch_comparison.py`, 40 paired seeds, 4 robots, one query at 100 s, 60 s timeout; `results/dispatch_comparison/`). Success rate:

| condition | global | auction | hungarian | search | search, solo |
|---|---|---|---|---|---|
| default | 0.53 | 0.50 | 0.55 | 0.95 | 0.63 |
| 30% packet loss | 0.53 | 0.48 | 0.53 | 0.88 | 0.68 |
| 4 m comm range | 0.53 | 0.43 | 0.55 | 0.93 | 0.65 |
| server crash at 50 s | 0.53 | 0.50 | 0.00 | 0.95 | 0.63 |
| frequent moves (15 to 45 s) | 0.35 | 0.30 | 0.38 | 0.95 | 0.55 |
| responsible robot crashes 2 s after taking the query on | 0.13 | 0.10 | 0.13 | 0.80 | 0.55 |

Search beats every single-robot protocol in every condition (+0.35 to +0.70, all significant) and beats its own solo version by +0.20 to +0.40 (all significant), so the cooperation itself, not only the search, carries the gain. Sharing empty maps and claiming goals each add about +0.15 in the default condition; under 30% loss neither is significant on its own, and at 4 m range the maps are not either. Hungarian assignment is the best single-robot protocol while the server is up and fails every query once it is down.

**Take-over.** In the crash condition the robot carrying the query (the dispatched robot, or the search's chaser once it has seen the target) crashes 2 s after taking it on. Single-robot protocols lose the query unless the robot was already within reach (0.10 to 0.13). Search with take-over succeeds on 0.80 against 0.25 without it (+0.55 ± 0.16*). Without a crash the take-over never fires: the results with and without it are identical in the other five conditions.

**Costs.** A successful search takes longer than a successful single-robot dispatch (12 to 17 s against about 6 s), because it is mostly succeeding on the queries single-robot dispatch fails, and it uses every free robot during the search. It sends about 500 kB more per query over the 65 s after the query.

**Crashed robots as obstacles.** A crashed robot stays where it stopped. Every robot remembers the crashed robots it has sensed with its proximity sensor and plans around them; a robot held by the safety stop for 2 s next to one replans its route. Without this, a robot behind a crashed one in a corridor waited for ever. It applies to every strategy and dispatch mode, and changes nothing in runs without robot crashes.

**Limitations.** The auction's outcome is computed directly rather than through the message layer. Helpers stop patrolling while they search. Cells count as seen when their centre is in line of sight.

## References

To be checked before submission.

- Kamal, Farrell and Roy-Chowdhury (2013). Information weighted consensus filters and their application in distributed camera networks. *IEEE Transactions on Automatic Control*.
- Battistelli and Chisci (2014). Kullback-Leibler average, consensus on probability densities, and distributed state estimation with guaranteed stability. *Automatica*.
- Olfati-Saber (2007). Distributed Kalman filtering for sensor networks. *IEEE Conference on Decision and Control*.
- Xiao, Boyd and Lall (2005). A scheme for robust distributed sensor fusion based on average consensus. *Information Processing in Sensor Networks*.
- Julier and Uhlmann (1997). A non-divergent estimation algorithm in the presence of unknown correlations. *American Control Conference*.
- Blom and Bar-Shalom (1988). The interacting multiple model algorithm for systems with Markovian switching coefficients. *IEEE Transactions on Automatic Control*.
- Singer (1970). Estimating optimal tracking filter performance for manned maneuvering targets. *IEEE Transactions on Aerospace and Electronic Systems*.
