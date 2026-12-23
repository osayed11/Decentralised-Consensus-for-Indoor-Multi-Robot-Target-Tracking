# Multi-Robot Indoor Target Search & Tracking — Simulation

2D simulation of N robots searching for and tracking K relocating targets in an
indoor floor plan.  Built to the spec in `docs/simulation-spec.md`.  The simulation
infrastructure, independent estimation, centralized fusion and decentralized
hybrid consensus (with a defence against false reports) are implemented. Queries
can be answered by global nearest-route dispatch, a central server (Hungarian or
greedy), a contract-net auction, or decentralised cooperative search (the default).
The paper source and figure scripts are in `report/`.

## Module status

| Module | Status | Contents |
|---|---|---|
| `sim/environment.py` | complete | floor plan (default house/office, or from 2D array / image / .npy / .txt), occupancy grid, inflation, free-space sampling, Bresenham line-of-sight |
| `sim/robot.py` | complete | holonomic point-mass (default, with acceleration limit and corner lookahead) or diff-drive kinematics, waypoint following, range + Gaussian-noise sensor (optional LOS), `Belief` container |
| `sim/target.py` | complete | random relocation (uniform / exponential / fixed / none); carried (walked along a planned path at `carry_speed`) or teleport; `pause_relocation()` / `resume_relocation()` |
| `sim/planning.py` | complete | A* on the inflated grid, 8-connected, string-pulled waypoints |
| `sim/faults.py` | complete | unexpected robot and central-server failures: constant-risk probability or fixed time, permanent or temporary (see Failures) |
| `sim/dispatch.py` | complete (pipeline) | `query_target()` → select robot → pause relocation → plan to belief → drive → success / failure + logging |
| `sim/harness.py` | complete | `SimConfig` (YAML/JSON/dataclass), `Simulation` step loop, `run_trials`, `run_sweep`, CSV logs, mean/std/95% CI aggregation |
| `sim/estimator.py`, `sim/messages.py` | complete | shared resting/carried (IMM) filter, or the single static Kalman filter, with innovation gating and belief reset; agreed message formats |
| `sim/visualize.py` | complete | 2D view (robots, sensor circles, true target, beliefs + covariance ellipses, comm edges), animation / frame export, result plots |
| `sim/strategies.py`, `sim/consensus.py` | complete | All three strategies run the shared estimator (`sim/estimator.py`); `independent`, `centralized` and `decentralized` (hybrid consensus, see below) are implemented. See `docs/SHARED_COMPONENTS.md` |
| `sim/comms.py` | complete | range-based graph, packet loss (own random stream), delivery to `robot.inbox`, per-message log and cost metrics. See `docs/SHARED_COMPONENTS.md` |
| `sim/dispatch.py::select_robot_for_dispatch` | complete | Shortest feasible planned route to each available robot's own estimate; no target truth or covariance in selection |
| `sim/dispatch_selection.py` | complete | Confidence-constrained nearest route, Gaussian-mixture endpoint bound and explicit nearest-route fallback |
| `sim/dispatch_allocation.py` | complete | Who answers a query: `global`, `hungarian`, `central_greedy`, `auction` (see `dispatch_mode` below) |
| `sim/dispatch_search.py` | complete | Query-time cooperative search: shared empty-cell maps, goal claims, heartbeat take-over after a crash |
| `sim/dispatch_experiments.py`, `sim/dispatch_analysis.py` | complete | Matched single-query selection study and its paired analysis |
| `sim/safety.py`, `sim/exploration.py`, `sim/tracking.py` | complete | Local collision avoidance, private exploration memory for patrol, explore/track/reacquire navigation |

Gate default: a relocation reset needs 3 outlier sightings in a row
(`strategy_kwargs: {confirm: 3}`); one far sighting is withheld, not fused.


## Install / run

```bash
pip install -r requirements.txt      # tested with Python 3.13; pillow or ffmpeg for animation export
pytest -q tests                                              # shared components
python scripts/run_experiments.py --config sim/configs/default.yaml --trials 10
python scripts/demo.py --duration 120                          # live animation (2x real time; --speed 1 for real time)
python scripts/demo.py --save results/demo.gif --duration 60   # export
```

Sweeps (each value becomes its own results folder plus a combined `sweep_<param>.csv`):

```bash
python scripts/run_experiments.py --config sim/configs/scalability.yaml --sweep n_robots 2,4,6,8 --trials 20
python scripts/run_experiments.py --config sim/configs/faults.yaml --sweep packet_loss_prob 0,0.2,0.5 --trials 20
python scripts/run_experiments.py --config sim/configs/default.yaml --sweep strategy independent,centralized,decentralized
```

Report experiments (headline comparison, communication-range, team-size, packet-loss,
line-of-sight and multi-target sweeps, error around a server crash) and the plots:

```bash
python3 scripts/run_paper_experiments.py --list
python3 scripts/run_paper_experiments.py                  # all, about 35 min on 10 cores
python3 scripts/make_figures.py                           # results/paper/figures/*.png and tables.md
```

Consensus ablation (every strategy and consensus variant on several scenarios,
paired by seed, run in parallel; writes `results/consensus_ablation/runs.csv`
and `paired.csv`, the paired differences from the full method with 95% CIs):

```bash
python3 scripts/run_consensus_ablation.py --seeds 20
python3 scripts/run_consensus_ablation.py --seeds 5 --scenarios default,teleport --variants full,no_trust
python3 scripts/run_consensus_ablation.py --scenarios robustness --variants independent,centralized,full --out results/robustness
python3 scripts/run_consensus_ablation.py --report results/consensus_ablation/runs.csv
```

### Reproducing the report

Every number and data figure in the paper comes from the commands below, run from the
repository root. All runs are seeded, so they reproduce exactly. Each command writes its CSVs
under `results/`. The result sets the paper uses (`results/paper/`, `results/robustness/`,
`results/consensus_ablation/`, `results/dispatch_comparison/` and the summary files of
`results/dispatch/study_defence_default/`) are kept in git, so the tables and figures can be
checked and redrawn without re-simulating; other output folders are regenerated.

| Paper item | Command | Output |
|---|---|---|
| Table II (tracking), broadcast interval, team size, attack | `python3 scripts/run_paper_experiments.py --experiments headline,range,loss,teamsize,rate,adversarial` | `results/paper/*.csv`, summary in `results/paper/tables.md` (`python3 scripts/make_figures.py`) |
| Outage and robot-crash rows of Fig. 3 | `python3 scripts/run_consensus_ablation.py --scenarios robustness --variants independent,centralized,full --out results/robustness` | `results/robustness/runs.csv`, `paired.csv` |
| Ablation of empty checks and trust weights | `python3 scripts/run_consensus_ablation.py --seeds 20` | `results/consensus_ablation/paired.csv` |
| Three-robot selection study | `python3 scripts/run_dispatch_experiments.py --out results/dispatch/study_reproduction` | per-cell `queries.csv` and summary (paper run: `results/dispatch/study_defence_default/`) |
| Table IV and the query results (four robots, 40 seeds) | `python3 scripts/run_dispatch_comparison.py --seeds 40` | `results/dispatch_comparison/runs.csv`, `report.md` |
| Localisation rescored requiring valid beliefs (44/50, 26.8 s, 32.2 s) | `python3 report/rescore_valid_beliefs.py` | printed table |
| Figs. 2, 3 and 4 | `python3 report/make_report_figures.py` | `report/figures/` |

`report/make_report_figures.py` re-simulates Fig. 2 (seed 0, decentralised, `sim/configs/default.yaml`,
state at 20.1 s) and Fig. 4 (seed 34 of the query study, nearest-route dispatch and cooperative
search); Fig. 3 is read from the CSVs above, so run those first. Fig. 1 is drawn in TikZ inside
`report/main.tex`, which also holds the paper source (`references.bib`, `figures/`).

## Per-step loop (`Simulation.step`)

1. apply scheduled robot failures
2. targets relocate if due (unless paused by a dispatch)
3. `comm.build_graph(robots, t)`
4. each robot senses; `strategy.update_belief(...)` and `strategy.detect_relocation(...)`; inbox is cleared
5. `strategy.get_messages_to_send(...)` → `comm.send_message` / `comm.broadcast`; delivered messages land in `robot.inbox` for the next step
6. scheduled queries → `Dispatcher.query_target` → belief-only nearest-route selection
7. active dispatches advance (success if within `dispatch_success_radius` of the true target; failure on arrival-without-target, timeout, or robot failure)
8. idle robots patrol to random free goals via A*; all robots step kinematics
9. log

## Outputs (`results/<name>/`)

* `trial_XXX_steps.csv` — per (t, target, robot): true pos, robot pos, belief, error, observed flag, cumulative messages
* `trial_XXX_events.csv` — relocations (move starts; x, y = destination), arrivals, relocation detections, queries, dispatch outcomes, robot failures
* `trial_XXX_dispatch.csv` — one row per query: robot, start/end time, success, reason, belief error at dispatch, distance
* `trials.csv` — one row per trial: `rmse_mean`, `frac_robots_localised`, `rmse_worst`, `rmse_best`, `time_all_localised`, `search_success_all`, `time_any_localised`, `messages_sent`, `bytes_sent`, `dispatch_success_rate`, `dispatch_time_mean`, …
* `summary.csv` — mean / std / 95% CI / n per metric
* `config.json`

## Dispatch selection and evaluation

`sim/dispatch.py` executes dispatches; `sim/dispatch_selection.py` provides
nearest-route and confidence-constrained policies. The latter chooses the
shortest eligible route meeting a model-based confidence threshold, with an
explicit nearest-route fallback. Selection uses beliefs, not target truth.
The default remains `dispatch_policy: nearest_route`.

```bash
# Full matched study (use a new directory after changing source/configuration):
python scripts/run_dispatch_experiments.py --out results/dispatch/study_reproduction --workers 4
python scripts/make_dispatch_figures.py --dir results/dispatch/study_reproduction

# Optional small run using the same entry point:
python scripts/run_dispatch_experiments.py --config sim/configs/dispatch_pilot.yaml --trials 3 --name dispatch_check
```

Methods, configuration, statistics and result-file definitions are documented in
[docs/dispatch-evaluation.md](docs/dispatch-evaluation.md). Supporting experiment
and analysis code stays in `sim/`; tests stay in `tests/`. Install SciPy and
Jinja2 for statistics and LaTeX export. Exact package versions are archived with
results rather than maintained in a separate root dependency file.

A [results section with measured numbers](docs/dispatch-evaluation.md#results),
one compact CSV and two selected figures under `results/paper/` are tracked so
teammates can inspect the findings after cloning. Use `--paper-dir results/paper`
with the figure command to regenerate that compact evidence set.

Generated evidence goes under `results/dispatch/`. The study reported in the paper,
`study_defence_default`, is kept in git without its per-cell raw records and source
archives (regenerate those with the command above). Existing run folders are
protected from incompatible overwrites.

## Target motion (`sim/target.py`)

By default the target is **carried**: when a move is due, a person picks it up and
walks it to a new uniformly random reachable position along a collision-free path
(the same planner the robots use) at `carry_speed` (1.2 m/s, twice the robots' top
speed), puts it down, and it rests for a time drawn from `relocation_dist`
(measured from arrival). Robots can see it while it is in transit.
`target_motion: teleport` restores the instant jump (equivalent to an infinite carry
speed), so carry speed can be swept as an experiment variable.

* Events: `relocation` when a move starts (x, y = destination), `arrival` when it is put down.
* Step log: `target_moving` marks steps where the target is in transit.
* Dispatch pausing only delays the *start* of a move; a target already being carried keeps going.
* Moves draw only on the target random stream, so runs stay paired across strategies and faults.

## Failures (`sim/faults.py`)

Failures are *unexpected*: each robot fails during a trial with probability
`robot_failure_prob`, at a moment drawn with constant risk (nothing hints that
it is coming). The central server has its own `coordinator_failure_prob`
(only the centralised strategy uses a server). Failures are permanent unless
`robot_downtime` / `coordinator_downtime` is set; a returning robot keeps its
stale beliefs unless `keep_belief_on_recovery: false`. Fixed-time failures
(`robot_failures: {1: 100.0}`, `coordinator_failure_time`) override the draw,
for controlled scenarios. All failure times are drawn at the start of the
trial from their own random stream, and targets, each robot's patrol and each
robot's sensor noise also have their own streams, so the same seed gives the
same failures for every strategy and a faulty run differs from its fault-free
twin only by the failure itself. Example configs: `failures.yaml`, `server_failure.yaml`.

## Resting / carried estimator (`sim/estimator.py`)

The shared estimator assumes the target is either **resting** or **being carried**
and runs an Interacting Multiple Model (IMM) filter: one Kalman filter per mode on
a shared position-and-velocity state, plus the probability of each mode.

* Resting: velocity is zero; position uncertainty grows slowly (`process_noise`).
* Carried: constant velocity with acceleration noise `accel_noise` for turns and
  stops; on steps without a sighting the velocity decays over `velocity_decay_time`,
  so an unseen carry coasts a few metres instead of through walls.
* Mode switches follow the mean rest and walk durations (`mean_rest`, `mean_walk`).
* Uncertainty is capped at walking pace (`init_speed_std`) and the building's
  spread (`max_pos_std`).
* `Belief.mean` / `cov` are the blended position, so dispatch, messages and
  consensus code see the same interface; `Belief.velocity` and `Belief.p_moving`
  are extra. If code outside the estimator overwrites `mean` / `cov` (e.g. a
  consensus step), the next update re-centres both modes on the new values.
* Gating, reset and the no-sighting rule are unchanged, except that a sighting is
  an outlier only if neither mode explains it.
* `strategy_kwargs: {model: static}` restores the single static filter (ablation).
  The step log has a `p_moving` column.

## No-sighting rule (`sim/estimator.py`)

The sensor never misses a target that is in range, so when a robot's believed
position is well inside its view (80% of sensor range, and visible if
line-of-sight sensing is on) and the target is not there, the shared estimator
clears the belief: a moved target lands at a random spot, so the old position
says nothing about the new one. The robot keeps a record of the check (when, and
the area it saw empty) so a neighbour's older belief pointing into that area is
recognised as stale. Decentralised robots share the check as an `absence`
message while they have no belief. A cleared robot is scored as guessing the
building centre (see Metrics). Switch off with `strategy_kwargs: {absence: false}`.
Trials report `n_absence_detections` next to `n_relocation_resets`.

## Decentralised hybrid consensus (`sim/strategies.py`, `sim/consensus.py`)

Each step, each robot:

1. uses each new neighbour empty check (newer than its own latest sighting) as
   negative information: the estimate is conditioned on the target being
   outside the disk seen empty and moment-matched, so it is pushed out of the
   disk and widened. It is cleared if the target has more likely been moved
   elsewhere: with the same move model as the trust weight (still in place
   with probability q = exp(-age/T_rest), else anywhere in the area), the
   probability that the estimate still describes the target is
   q*s / (q*s + (1-q)(1 - disk/area)), s = mass outside the disk; below
   `absence_floor` (0.5) the estimate is cleared;
2. runs the shared filter on its own sighting;
3. predicts its neighbours' estimates (sent last step) to now, dropping any that
   point into an area it found empty;
4. **relocation-aware layer:** the reference is whatever rests on the newest
   sighting; fresh sightings are gated against it; estimates get a trust weight
   (probability they still describe the target, from their disagreement with the
   reference and the time between the sightings); estimates trusted less than
   `trust_floor` are dropped, and if that drops the robot's own it has reset to
   its neighbours' information (`neighbour_reset` event);
5. **fusion:** trust-weighted Metropolis average of the estimates in information
   form, plus every kept fresh sighting added once;
6. broadcasts its fused estimate **without** its own fresh sighting, plus that
   sighting separately (each receiver adds it once; information moves one hop per
   step), or its empty check if it has no estimate.

No sighting is ever counted more than once, the team size is not needed, an
isolated robot behaves exactly like the independent strategy, and on a fully
connected network every robot fuses the same information.

Options (`strategy_kwargs`), for the ablations:

| Option | Values | |
|---|---|---|
| `engine` | `icf_ms` (default), `icf`, `ci` | `icf`: literal single-round ICF (scales sightings by the team size, overcounts on sparse networks); `ci`: covariance intersection of posteriors |
| `weighting` | `soft` (default), `hard`, `none` | `hard`: chi-square gate; `none`: plain consensus, no relocation layer |
| `share_absence` | `true` (default) | `false`: ignore neighbours' empty checks |
| `absence_update` | `truncate` (default), `clear` | `clear`: the old rule, forget the estimate if its mean is in the empty disk |
| `absence_keep` | `mixture` (default), `mass` | `mass`: clear only if less than `absence_floor` of the estimate's mass survives, ignoring its age |
| `absence_floor` | 0.5 (`mixture`), 0.05 (`mass`) | clearing threshold |
| `trust_floor` | `0.01` | estimates trusted less than this are dropped |
| `broadcast_period` | `0` | seconds between estimate broadcasts (0 = every step); fresh sightings are always sent at once |
| `share_velocity` / `advance_sightings` | `true` | adopt the velocity of a neighbour that saw the target more recently; carry a neighbour's one-step-old sighting forward by the velocity |
| `keep_velocity_correlation` (estimator) | `true` | after an outside position correction keep the velocity's correlation with position, so velocity is still learnt |
| `defence` | `true` | check each neighbour's own sightings (out of reach of anyone within comm range, contradicting my own sighting or a spot I can see to be empty, or too far from my estimate to have been travelled since it was last confirmed) and ignore the ones that fail; a neighbour caught `strike_limit` (3) times in `strike_window` (10 s), or accused by `accuse_quorum` (2) others, is ignored altogether; `max_target_speed` (3 m/s) bounds the travel |

The centralised strategy accepts the same empty-check rule
(`strategy_kwargs: {absence_update: truncate}`; default `clear`, the original
rule). Without it the centralised baseline is handicapped: its clients forget
the estimate on any empty check, which costs about 0.4 m on a carried target.
The report experiments use `truncate` for the main centralised comparator and
`clear` as a separate row.

`kcf` is a Kalman Consensus Filter baseline (Olfati-Saber 2007): neighbourhood
measurement fusion plus a consensus term on the estimates, with no relocation
handling, no empty-check sharing, and no protection against counting a
sighting twice.

Compromised robots (`n_spoofers`, `spoof_start`, `spoof_offset` in the config) report every target at a fabricated position from `spoof_start`; they are left out of the accuracy metrics. Gate decisions are scored against the truth (`gate_false_reset_rate`, `gate_false_outlier_rate`, `gate_missed_rate`, `gate_missed_small_rate`; see `sim/metrics.py`) and `n_neighbours_ignored` counts messages dropped by the defence.

Trials report `n_neighbour_resets`, `n_neighbour_absences` (cleared) and
`n_neighbour_truncations` (narrowed, not cleared) next to
`n_relocation_resets` and `n_absence_detections`.

## Metrics (accuracy and search efficiency, `sim/metrics.py`)

Each alive robot's own belief is scored against the true target position.
A robot with no belief yet counts as guessing the centre of the building; a
failed robot is excluded from the moment it fails. Per time step:

| metric | meaning | role |
|---|---|---|
| `rmse_mean` | RMSE over alive robots and time | headline accuracy |
| `frac_robots_localised` | average share of robots within `localised_threshold` (1 m) | companion |
| `rmse_worst` | RMSE of the worst robot each step | robustness view |
| `rmse_best` | RMSE of the best robot each step | "does anyone know" |
| `time_all_localised` / `search_success_all` | first time every alive robot is within 1 m | headline search efficiency |
| `time_any_localised` / `search_success_any` | first time any robot is within 1 m | secondary |
| `robot_failure_err_before` / `_after` / `_increase` | survivors' mean error in the 10 s before vs 30 s after each robot failure | failure impact |
| `robot_failure_recovery_time` / `_recovered` | time until survivors' error is back at the pre-failure level (share that recovered) | failure impact |
| `coordinator_failure_*` | the same around a server failure, over all alive robots | failure impact |
| `nees_mean` / `nees_median` / `nees_frac_in_95` | normalised estimation error d'P⁻¹d over alive robots with an estimate: consistent filter has mean 2, median 1.39, 95% of steps below 5.99 | calibration |
| `reloc_err_mean` | team mean error from the start of each move until `relocation_window` (30 s) after the target is put down | relocation handling |
| `reloc_time_any` / `reloc_time_all` | time from put-down until any / every alive robot is within 1 m; a move not relocalised before the next one counts as the whole interval | relocation handling |
| `reloc_found_all` / `n_moves_scored` | share of moves every robot relocalised before the next move / number of completed moves | relocation handling |

The whole-run RMSE averages relocation handling away because moves are rare;
the `reloc_*` metrics score only the time around each move. The moves depend
only on the seed, so they pair across strategies.

The step logs keep the raw `error` (NaN without a belief) and add `error_eval`
(the value the metrics use) and `has_belief`.

## Plotting

```python
import pandas as pd, matplotlib.pyplot as plt
from sim.visualize import plot_error_over_time, plot_rmse_over_time, plot_metric_bars, plot_degradation
plot_error_over_time(pd.read_csv("results/default/trial_000_steps.csv"), events_df=pd.read_csv("results/default/trial_000_events.csv"))
plot_rmse_over_time("results/default")
plot_metric_bars(pd.read_csv("results/default/sweep_strategy.csv"), "time_all_localised", group="sweep_value")
plot_degradation(pd.read_csv("results/faults/sweep_packet_loss_prob.csv"), "rmse_mean", hue=None)
plt.show()
```

### Who answers a query (`dispatch_mode`)

The policies above run inside a dispatcher that reads every robot's belief
instantly (`dispatch_mode: global`), which no real team could do
without a coordinator that never fails and links that never drop. The other
modes model how the team is organised and pay for it:

| mode | organisation | how a robot is chosen |
|---|---|---|
| `global` | none (upper bound) | the policy above over every robot's belief |
| `hungarian` | centralised | the server assigns all queries due together by optimal assignment on route length to its fused belief; nothing is dispatched while it is down |
| `central_greedy` | centralised | the same server, serving queries one by one, nearest free robot each |
| `auction` | decentralised | contract-net: a random entry robot floods a call for bids (`dispatch_hop_limit`, each hop losing messages with `packet_loss_prob`); the lowest route to the bidder's own belief wins. The outcome is computed directly rather than through the message layer |
| `search` | decentralised | query-time cooperative search (`sim/dispatch_search.py`): the query floods through the network, every robot reached searches using the consensus belief, `p_stay` and a shared map of where each target has been seen absent (merged by element-wise max), avoiding goals claimed by closer neighbours; the first robot to see the target is dispatched to it, and if it crashes the others resume the search once its heartbeat stops (`found_ttl`). `search_options` sets `helpers`, `share_maps`, `claims`, `found_ttl` and the periods (`SearchOptions`) |
| `strategy` | matches the tracker | `hungarian` for centralised, `search` for decentralised, `global` otherwise |

The default is `search`.

`python3 scripts/run_dispatch_comparison.py --seeds 40` compares them on the same seeds
(with search ablations and loss, range, server-crash and frequent-move
conditions) and writes `results/dispatch_comparison/report.md`.

## Config keys

See `SimConfig` in `sim/harness.py`; every field can be set from YAML/JSON.
Key ones: `n_robots`, `n_targets`, `strategy`, `strategy_kwargs`, `max_speed`, `max_accel`, `sensor_range`,
`comm_range`, `sensor_noise_std`, `use_line_of_sight`, `kinematics`, `robot_failure_prob`, `robot_downtime`, `keep_belief_on_recovery`, `coordinator_failure_prob`, `coordinator_failure_time`, `coordinator_downtime`,
(`holonomic` | `diffdrive`), `relocation_dist/min/max/mean`, `packet_loss_prob`,
`robot_failures` (`{robot_id: t}`), `query_times` / `query_interval`,
`dispatch_success_radius`, `dispatch_timeout`, `dispatch_mode`, `dispatch_hop_limit`, `search_options`, `n_spoofers`, `dt`, `time_limit`, `n_trials`, `seed`.
