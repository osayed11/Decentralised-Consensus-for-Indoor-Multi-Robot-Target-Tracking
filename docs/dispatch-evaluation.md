# Dispatch evaluation protocol and report guide

This is repository methodology documentation. The executable protocol is
`sim/configs/dispatch_study.json`. Conclusions must come from generated results,
not from the selection score or the small integration pilots.

## Results

**The evaluated confidence-constrained rule did not establish a reliable
improvement over nearest-route dispatch.** This is a measured finding, not an
assumption that uncertainty is unhelpful in every setting.

The completed protocol-v2 study contains 945 simulations: 135 exploratory runs
(seeds 100-104) and 810 evaluation runs (seeds 1000-1029). Only evaluation runs
are reported below. Each table cell contains 30 paired seeded trials. Policies
use identical query-time positions, beliefs, covariances and route costs,
verified by the analysis. The confidence threshold was fixed at 0.9.

| Condition | Architecture | Nearest route | Covariance only | Covariance + p_stay |
|---|---|---:|---:|---:|
| Default | independent | 19/30 | 19/30 | 19/30 |
| Default | centralized | 18/30 | 18/30 | 18/30 |
| Default | decentralized | 19/30 | 19/30 | 19/30 |
| Frequent relocation | independent | 12/30 | 13/30 | 13/30 |
| Frequent relocation | centralized | 13/30 | 13/30 | 13/30 |
| Frequent relocation | decentralized | 12/30 | 13/30 | 13/30 |
| 30% message loss | independent | 19/30 | 19/30 | 19/30 |
| 30% message loss | centralized | 18/30 | 18/30 | 18/30 |
| 30% message loss | decentralized | 19/30 | 19/30 | 19/30 |

Counts are physical successes by the 60-second dispatch deadline over **all
issued queries**, including rejected queries in the denominator. For example,
19/30 is 63.3%; its Wilson 95% interval is [45.5%, 78.1%]. The same seeds are
reused across architectures and conditions, so this table is not a collection
of independent experiments to pool into one significance test.

In the default and message-loss conditions, neither uncertainty-aware variant
changed any selections from nearest route. Under frequent relocation, each
variant changed one selection in the independent architecture and one in the
decentralised architecture, converting a failure into success in each case.
Both architecture-specific improvements occurred on **the same underlying
seed, 1001**; they must not be described as independent discoveries. The paired
success difference in each affected cell was +3.33 percentage points, with a
conservative pointwise 95% interval of **[-13.55, +19.46] percentage points**.
Intervals include zero; comparisons without discordant outcomes also retain
nonzero uncertainty ([-13.59, +13.59] percentage points). No superiority or
equivalence claim follows from these results.

Across 270 evaluation query cases per policy, each uncertainty-aware variant
changed only two choices. Covariance-only selection fell back on 121 cases;
the mixture variant fell back on 123. Each policy rejected 66 queries; none
remained unfinished. These totals are descriptive counts over correlated
scenario/architecture cases, not an additional pooled inferential analysis.
Fifty of nearest-route's 149 successful queries ended more than 1 m from the
planned endpoint: the robot can acquire the target along its route despite an
incorrect destination. Endpoint uncertainty and complete dispatch success
therefore measure different things.

### Evidence available immediately after cloning

The compact [numerical results CSV](../results/paper/dispatch_summary.csv)
contains all 27 evaluation cells, sample sizes, success counts and Wilson
intervals, timing/distance means, selection changes, fallback/rejection counts,
and paired success differences with their intervals. Paired-effect columns are
blank for the reference policy. The two selected figures follow the existing
`results/paper/` convention and are deliberately tracked despite the general
results ignore rule.

![Selection changes and fallback rates](../results/paper/figures/dispatch_policy_activity.png)

The activity plot shows how rarely the constraint distinguished between robots.
A high fallback count is a limit of this rule in these conditions, not evidence
of an improvement.

![Illustrative changed dispatch choice](../results/paper/figures/dispatch_changed_choice_example.png)

The example is the decentralised frequent-relocation trial at seed 1001. It was
selected after analysis to explain a changed decision, not to estimate average
performance. Dashed lines are planned routes, not realised trajectories;
ellipses have 2-sigma principal axes and are not 95% confidence regions. Target
truth is shown only for offline interpretation, never supplied to selection.

### Interpretation and reproduction

The evidence supports a narrow conclusion: the proposed threshold rarely
changed the nearest-route decision, and the small observed gains have wide
uncertainty. It does not establish that confidence is irrelevant, that the
policies are equivalent, or that dispatch outcomes substitute for tracking
accuracy. One map, homogeneous robots, perfect permitted-region detection,
exact robot self-localisation, proximity-only success, teleport relocations
and a single fixed-destination query limit external validity. Threshold replay
is a decision sensitivity diagnostic, not a measurement of counterfactual
outcomes at untested thresholds.

The measurements were collected on 12 December 2026 using the archived
pre-cleanup simulation source. Subsequent entry-point/documentation cleanup
left simulator, selection and statistical calculations unchanged. Saved
simulation and analysis source archives and raw records are retained locally
under `results/dispatch/study_v2/`; the bulky dataset is not included in Git.
Teammates can inspect the CSV/figures immediately or reproduce the full study
using the commands below. To regenerate the curated evidence after a fresh run:

```bash
python scripts/run_dispatch_experiments.py --out results/dispatch/study_reproduction --workers 4
python scripts/make_dispatch_figures.py --dir results/dispatch/study_reproduction --paper-dir results/paper
```

## Question and declared comparisons

Does confidence-constrained robot dispatch improve physical target acquisition
over nearest-route dispatch, under otherwise identical simulation conditions?
The primary contrast is covariance-plus-relocation-confidence versus nearest
route, separately within each architecture and condition. Covariance-only is an
ablation. The confidence threshold is fixed at 0.9 before evaluation; no search
for the best threshold is performed using evaluation outcomes.

Independent, centralised and decentralised information sharing use the shared
map, sensing, motion, patrol, estimator and safety implementations. Centralised
uses the truncate absence rule as in the strongest existing paper comparator.
Cells cover defaults, 10–30 s rest intervals (frequent relocation) and independent
30% packet loss. There are three robots and one target. LOS is enabled. At 60 s
one query selects a fixed destination. Teleport motion ensures the existing
pause holds the target stationary throughout dispatch. Timeout is 60 s; the
trial horizon is 121 s. These decisions isolate selection from replanning.

Five exploratory seeds, 100–104, are separate from 30 evaluation seeds,
1000–1029. Each cell uses the same seeds across the three policies. The resulting
945 trials comprise 135 exploratory and 810 evaluation trials. The analysis
explicitly checks identical query-time candidate inputs across policies. The
seeded trial is the statistical unit; time steps and robot rows are not treated
as independent replicates. These seeds were declared after earlier integration
pilots on seeds 0–2, so this is a prospective evaluation of the current design,
not an independent external validation.

## Outcomes and uncertainty

Primary: physical success by the deadline, over all queries. Rejections and
unfinished queries remain unsuccessful in that denominator. Marginal intervals
are Wilson intervals, including nonzero uncertainty for all-success samples.
Paired success differences use discordant trial counts: improvement probability
minus harm probability. Simultaneous 97.5% exact Clopper–Pearson intervals for
those two probabilities give a conservative 95% difference interval by the
union bound. This remains informative about uncertainty when no choices differ.

Secondary: time to successful completion capped at 60 s, assigning the deadline
to every unsuccessful query; actual dispatched distance per issued query
(zero for no launch); selection changes, fallback, rejection and unfinished
counts; endpoint coverage and success away from the endpoint. Time and distance
differences use 10,000 paired seed bootstrap resamples, fixed analysis seed 226.
A zero-width bootstrap interval for identical observed differences is flagged
and is not evidence of equivalence. Continuous intervals can be unstable when
only a few trials change. All intervals are pointwise: there is no familywise
significance claim across conditions, architectures or metrics.

Selected-query endpoint coverage is compared with the model-based bound in
five probability bins. It is a conservative-bound diagnostic, not an assertion
that predicted and observed probabilities should be equal. Pooling scenarios
uses seed-cluster bootstrap intervals. Sparse bins and selection effects limit
interpretation. Sensitivity replays thresholds 0.5, 0.7, 0.9 and 0.95 on stored
snapshots for both seed splits. These are *decision* comparisons only: outcomes
for alternative selected robots cannot be recovered from snapshot replay.

## Reproduction and files

Install the README dependencies plus SciPy (statistics), Jinja2 (LaTeX export)
and pytest. From the
repository root, with the chosen Python environment:

```bash
python -m pytest -q tests
python scripts/run_dispatch_experiments.py --out results/dispatch/study_reproduction --workers 4
python scripts/make_dispatch_figures.py --dir results/dispatch/study_reproduction
```

The study runner archives actual source in `source.zip`, including uncommitted
files, and writes source hashes, environment/package metadata, protocol and
completion status. It refuses incompatible overwrites. An interrupted run can
reuse completed cells only with unchanged source/configuration. Each cell keeps
query, candidate and event records, summary metrics, map and manifest. Full
step histories are omitted to control storage; the existing pilot runner still
records them when a detailed animation/history is needed. All figure inputs
are preserved; regenerate figures without rerunning simulation. Generated
results remain under `results/dispatch/` and are Git-ignored, so archive this
directory separately for submission. Keep source archives and results together.

The completed study preserves simulation-time source in `source.zip`; final
analysis/export source is in `analysis_source.zip`. `analysis_manifest.json`
records both archives, artifact hashes, analysis packages and whether the
simulation core remained unchanged. Export compatibility/dependency corrections
may change analysis code without rerunning physics. Use `requirements-analysis.txt`
for saved-result reproduction. Exact dependency lists live with result archives,
not in a dispatch-specific root requirements file.
Resume simulation only from its matching archived source; use a new output
directory when source/configuration has changed.

The analysis creates `analysis_trials.csv`, `evaluation_summary.csv`,
`paired_differences.csv`, `endpoint_coverage.csv`, `sensitivity_decisions.csv`,
LaTeX tables, five aggregate PNG/PDF figures, an illustrative changed-choice
figure when available, and generated `findings.md`. The existing
`summary.csv` normal intervals are legacy pilot summaries; report the study's
paired and Wilson intervals instead. Figure generation is deterministic given
the recorded inputs; PDF metadata can vary without changing plotted values.

## Paper and contribution evidence

Use one compact methodology paragraph, a policy activity panel and a paired
outcome plot; fit the dispatch contribution around the team's core estimation
comparison within the 5–6-page limit. The generated tables contain the exact
numbers; state sample counts, interval definitions, failure denominators and
the difference direction. Report fallback and changed-selection counts even
when they undermine the hypothesis. If confidence selection rarely changes
decisions or fails to improve outcomes, that is a valid negative finding.

Scope limitations: one known map, homogeneous robots, exact self-localisation,
perfect permitted-region detection, teleport relocations, one query, a heuristic
IMM/relocation-confidence model, proximity-only success and no query traffic
cost. A high endpoint bound is conditional on arrival; it does not guarantee
meeting the timeout. Successful en-route encounters can occur despite incorrect
endpoints. Physical robot safety can delay a dispatch. No result here establishes
general optimality or robustness to every fault or continuously carried targets.

Contribution evidence consists of the selector and probability derivation,
baseline and integration tests, query/outcome instrumentation, fixed protocol,
paired statistics, source archiving and reproducible analysis/figures. Preserve
focused version-control commits and the generated outputs. Prepare the personal
200-word contribution statement from work actually completed and understood;
do not attribute teammates' simulation or estimator code to this contribution.
Record AI assistance accurately in the team's required declaration. A grade
cannot be guaranteed; understanding and defensible interpretation matter.

Protocol v2 suppresses passive exploration-map refresh after the initial footprint for computational efficiency. These maps never choose patrol or dispatch goals. A regression test verifies unchanged positions, beliefs and sensor/patrol RNG states. The interrupted v1 run is preserved as aborted and is not analysed.

## Selection implementation and small runs

### Nearest-route baseline

Each query selects a robot using its current estimate of the requested target.
For every available robot, the selector plans a route to that robot's own belief
mean and measures the route with `path_length([robot.position] + path)`. It
chooses the smallest `(route_length, robot_id)` pair, so exact ties are resolved
by robot ID independently of input order. Covariance is not required or scored.
The existing interface is preserved; the selector reads only `target.id`.

Failed and busy robots are excluded. Missing beliefs, malformed or non-finite
position vectors, out-of-map estimates and infeasible routes are skipped. An
empty route is accepted at zero cost only if the robot is already within its
waypoint tolerance of the estimate. Selection does not change robot state.
The planner can snap an obstructed estimate to nearby free space: the score is
the route to that adjusted endpoint, matching dispatch execution. Out-of-map
estimates are rejected before the planner can clip their coordinates.
If no candidate qualifies, the existing dispatcher records `no_robot_available`;
candidate-level rejection diagnostics identify unusable beliefs and routes.

This is a nearest-route baseline, not expected travel distance to the true
target or an uncertainty-aware policy. A robot may have a short route to an
incorrect estimate. Actual success, elapsed time and distance are still judged
by the existing dispatch pipeline. Relocation pausing and belief-based replanning
retain their existing behaviour (see the README target-motion section).


### Confidence-constrained dispatch (`sim/dispatch_selection.py`)

Set `dispatch_policy: confidence_constrained` to choose the shortest eligible
route meeting `dispatch_confidence_threshold` (default 0.9). If no eligible robot
meets the threshold, select the nearest eligible route and mark
`confidence_fallback: true`. If no route is eligible, reject the query. Exact
ties use robot ID. `dispatch_policy: nearest_route` remains the simulator default
and uses the identical route eligibility with no confidence constraint.

For candidate i, let mu_i and P_i be its query-time belief, g_i the planner's
actual endpoint, R the success radius and epsilon_i its waypoint tolerance.
Define a_i = max(R - epsilon_i - ||g_i - mu_i||, 0). The endpoint confidence is

    q_i = s_i * (1 - exp(-a_i^2 / (2 * lambda_max(P_i))))

where s_i is `p_stay`, or 1 with `dispatch_use_p_stay: false` for the covariance-only
ablation. A target error P_i^(1/2) Z has squared norm at most
lambda_max(P_i) ||Z||^2; ||Z||^2 has a chi-squared distribution with 2 degrees of
freedom. The triangle inequality accounts for arrival tolerance and snapped
goals. Ignoring success from the mixture's elsewhere component gives the factor
s_i. Thus q_i is a conservative endpoint probability **under this belief model**,
conditional on reaching the endpoint and a stationary target. For isotropic
covariance and zero tolerance/offset the Gaussian term is the exact disk mass.
Singular positive-semidefinite covariances are supported, including a point
belief. Missing, asymmetric, non-finite or non-positive-semidefinite covariance,
or invalid `p_stay`, produces unknown confidence, which cannot meet a positive
threshold. Such a route remains available to the nearest-route fallback.

This is a declared decision rule, not an optimal expected-distance/time policy.
The 0.9 threshold is an interpretable design choice, not fitted to the pilot.
The bound relies on calibration; the IMM's Gaussian summary, its relocation
weight and the exponential relocation model are approximations. It ignores
encounters along the route, traffic delays and timeouts, and does not predict
future observations. The simulator can report success before the endpoint.
All of these effects must be assessed from actual dispatch outcomes.

The one-off decision is architecture-independent and reads only `target.id`.
`DispatchSelectionPolicy` preserves the callable selector interface; the
dispatcher records the policy, reason, selected confidence, threshold and
fallback flag. Recorded candidates include `endpoint_confidence`,
`confidence_status`, `meets_confidence` and `use_p_stay`, using the actual policy
decision without re-running selection. No estimator or strategy code changes.

```bash
python scripts/run_dispatch_experiments.py --config sim/configs/dispatch_confidence_pilot.yaml
python scripts/run_dispatch_experiments.py --config sim/configs/dispatch_confidence_pilot.yaml --no-use-p-stay --name confidence_covariance_only_pilot_v1
python -m pytest -q tests/test_dispatch_selection.py tests/test_dispatch_experiments.py
```

Use the same seeds, sensing and navigation for nearest-route and confidence
policies. New manifests use schema version 2. Older pilot-v1 files are preserved
as historical schema-1 results; re-run the baseline into a new directory for
comparisons with the current code. A high fallback rate means the constraint
rarely changes dispatch decisions; it is an experimental finding, not evidence
of improvement. The completed matched study and paired statistical analysis are
described above; additional seeds, environments and scenarios remain extensions.


### One entry point, two run sizes

The default command runs the fixed study; `--protocol` selects another study
JSON. `--config` runs one explicit YAML/JSON configuration and accepts `--trials`,
`--seed`, `--strategy`, `--policy`, `--confidence`, `--use-p-stay` /
`--no-use-p-stay`, and `--name`. Study and configuration options cannot be mixed.
The small-run path uses the same recorder as study cells and keeps full step
histories for debugging. There is no separate pilot executable.

Historical archives retain the filenames and commands used to create them.
To resume an old run, restore its archived source; to run the current source,
choose a new output directory. The entry-point consolidation leaves simulator,
selection and statistical calculations unchanged.
