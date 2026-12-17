"""Paired trial analysis; no simulation or policy tuning occurs here."""
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import beta, norm

from .dispatch_selection import endpoint_confidence


KEYS = ["split", "condition", "architecture", "seed"]


def wilson(successes, n):
    if not n:
        return np.nan, np.nan
    z = norm.ppf(0.975)
    p = successes / n
    centre = (p + z*z/(2*n)) / (1 + z*z/n)
    half = z * np.sqrt(p*(1-p)/n + z*z/(4*n*n)) / (1 + z*z/n)
    return max(0., centre-half), min(1., centre+half)


def paired_binary_interval(a, b):
    """Conservative 95% paired risk-difference interval (a minus b).

    Difference = P(a=1,b=0) - P(a=0,b=1). Simultaneous 97.5% exact
    Clopper-Pearson intervals for the two discordance probabilities give
    at least 95% joint coverage by the union bound, including zero discordance.
    """
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    if len(a) != len(b) or not len(a):
        raise ValueError("paired nonempty arrays required")
    n = len(a)
    def bounds(k):
        return (float(beta.ppf(0.0125, k, n-k+1)) if k else 0.,
                float(beta.ppf(0.9875, k+1, n-k)) if k < n else 1.)
    plus, minus = int((a & ~b).sum()), int((~a & b).sum())
    pl, pu = bounds(plus)
    ml, mu = bounds(minus)
    return (plus-minus)/n, pl-mu, pu-ml, plus, minus


def bootstrap_mean(values, repetitions=10000, seed=226):
    values = np.asarray(values, float)
    if not len(values) or not np.isfinite(values).all():
        raise ValueError("finite nonempty trial values required")
    rng = np.random.default_rng(seed)
    means = values[rng.integers(0, len(values), (repetitions, len(values)))].mean(axis=1)
    return float(values.mean()), *map(float, np.quantile(means, [0.025, 0.975]))


def prepare_trials(queries, candidates, protocol):
    if queries.duplicated(KEYS + ["variant"]).any():
        raise ValueError("expected exactly one query per seeded trial and variant")
    # Explicitly verify paired query inputs, not just shared seed labels.
    fields = ["robot_id", "robot_x", "robot_y", "belief_mean", "belief_cov",
              "last_seen", "p_stay", "eligibility", "planned_path_length"]
    for _, group in candidates.groupby(KEYS, dropna=False):
        reference = group[group.variant == "nearest"].sort_values("robot_id")[fields].reset_index(drop=True)
        for _, variant in group.groupby("variant"):
            pd.testing.assert_frame_equal(reference, variant.sort_values("robot_id")[fields].reset_index(drop=True))
    d = queries.copy()
    d["success_by_deadline"] = (d.outcome == "success").astype(int)
    d["completion_cost"] = np.where(d.success_by_deadline == 1,
                                     np.minimum(d.elapsed, d.dispatch_budget), d.dispatch_budget)
    d["distance_per_query"] = d.distance_travelled.fillna(0)
    reference = d[d.variant == "nearest"][KEYS + ["robot_id"]].rename(columns={"robot_id": "baseline_robot"})
    d = d.merge(reference, on=KEYS, validate="many_to_one", how="left")
    d["changed_selection"] = d.robot_id.fillna(-1) != d.baseline_robot.fillna(-1)
    expected = len(protocol["variants"])
    total = sum(s["n_seeds"] for s in protocol["splits"].values()) * len(protocol["conditions"]) * len(protocol["strategies"]) * expected
    if len(d) != total:
        raise ValueError("study grid is incomplete")
    if not d.groupby(KEYS).size().eq(expected).all():
        raise ValueError("missing variant in a paired trial")
    for split, spec in protocol["splits"].items():
        for _, cell in d[d.split == split].groupby(["condition", "architecture", "variant"]):
            if set(cell.seed) != set(range(spec["first_seed"], spec["first_seed"] + spec["n_seeds"])):
                raise ValueError("missing or unexpected seed")
    return d


def sensitivity_replay(candidates, thresholds):
    rows = []
    for keys, world in candidates[candidates.variant == "nearest"].groupby(KEYS):
        pool = world[world.eligibility == "eligible"].sort_values(["planned_path_length", "robot_id"])
        nearest = int(pool.iloc[0].robot_id) if len(pool) else -1
        for mixture in [False, True]:
            q = [endpoint_confidence(json.loads(r.belief_mean), json.loads(r.belief_cov),
                                      [r.endpoint_x, r.endpoint_y], r.success_radius, r.arrival_tolerance,
                                      r.p_stay if mixture else 1.) for r in pool.itertuples()]
            for threshold in thresholds:
                qualified = pool[np.asarray(q) >= threshold]
                chosen = int(qualified.iloc[0].robot_id) if len(qualified) else nearest
                rows.append(dict(zip(KEYS, keys), use_p_stay=mixture, threshold=threshold,
                                 selected_robot=chosen, changed_selection=chosen != nearest,
                                 fallback=bool(len(pool) and not len(qualified))))
    return pd.DataFrame(rows)


def analyse_study(directory):
    folder = Path(directory)
    protocol = json.loads((folder / "protocol.json").read_text())
    queries, candidates = (pd.read_csv(folder / name) for name in ("queries.csv", "candidates.csv"))
    trials = prepare_trials(queries, candidates, protocol)
    trials.to_csv(folder / "analysis_trials.csv", index=False)
    trials[(trials.split == "evaluation") & trials.changed_selection].to_csv(folder / "changed_cases.csv", index=False)
    evaluation = trials[trials.split == "evaluation"]
    summaries, differences = [], []
    for (condition, architecture, variant), d in evaluation.groupby(["condition", "architecture", "variant"]):
        n, successes = len(d), int(d.success_by_deadline.sum())
        lo, hi = wilson(successes, n)
        summaries.append(dict(condition=condition, architecture=architecture, variant=variant, n=n,
            successes=successes, success_rate=successes/n, success_low=lo, success_high=hi,
            mean_completion_cost=d.completion_cost.mean(), mean_distance=d.distance_per_query.mean(),
            changed_selections=int(d.changed_selection.sum()), fallback_count=int(d.confidence_fallback.sum()),
            rejected=int((d.outcome == "rejected").sum()), unfinished=int(d.censored.sum()),
            success_away_from_endpoint=int(d.success_away_from_endpoint.eq(True).sum())))
        if variant == "nearest":
            continue
        base = evaluation[(evaluation.condition == condition) & (evaluation.architecture == architecture) &
                          (evaluation.variant == "nearest")]
        pair = d.merge(base, on="seed", suffixes=("_policy", "_baseline"), validate="one_to_one")
        diff, low, high, improvements, harms = paired_binary_interval(pair.success_by_deadline_policy, pair.success_by_deadline_baseline)
        differences.append(dict(condition=condition, architecture=architecture, variant=variant,
                                metric="success_by_deadline", n=n, difference=diff, low=low, high=high,
                                improvements=improvements, harms=harms, degenerate_bootstrap=False))
        for metric in ["completion_cost", "distance_per_query"]:
            delta = pair[f"{metric}_policy"] - pair[f"{metric}_baseline"]
            diff, low, high = bootstrap_mean(delta, protocol["bootstrap_repetitions"], protocol["analysis_seed"])
            differences.append(dict(condition=condition, architecture=architecture, variant=variant,
                metric=metric, n=n, difference=diff, low=low, high=high,
                improvements=int((delta < 0).sum()), harms=int((delta > 0).sum()),
                degenerate_bootstrap=bool(delta.nunique() == 1)))
    pd.DataFrame(summaries).to_csv(folder / "evaluation_summary.csv", index=False)
    pd.DataFrame(differences).to_csv(folder / "paired_differences.csv", index=False)
    sensitivity_replay(candidates, protocol["sensitivity_thresholds"]).to_csv(folder / "sensitivity_decisions.csv", index=False)
    # Selected-query endpoint coverage: cluster by seed when pooling scenarios.
    calibration = []
    for (architecture, variant), group in evaluation.groupby(["architecture", "variant"]):
        d = group[group.launched & group.confidence_at_dispatch.notna()].copy()
        d["bin"] = pd.cut(d.confidence_at_dispatch, np.linspace(0, 1, 6), include_lowest=True)
        for label, cell in d.groupby("bin", observed=True):
            by_seed = cell.groupby("seed").agg(hits=("endpoint_within_capture", "sum"), n=("seed", "size"))
            rng = np.random.default_rng(protocol["analysis_seed"])
            sample = rng.integers(0, len(by_seed), (protocol["bootstrap_repetitions"], len(by_seed)))
            hits, counts = by_seed.hits.to_numpy()[sample], by_seed.n.to_numpy()[sample]
            estimates = hits.sum(axis=1) / counts.sum(axis=1)
            low, high = np.quantile(estimates, [0.025, 0.975])
            calibration.append(dict(architecture=architecture, variant=variant, confidence_bin=str(label),
                n=len(cell), seed_clusters=len(by_seed), predicted_bound=cell.confidence_at_dispatch.mean(),
                endpoint_coverage=cell.endpoint_within_capture.astype(float).mean(), low=low, high=high))
    pd.DataFrame(calibration).to_csv(folder / "endpoint_coverage.csv", index=False)
    return pd.DataFrame(summaries), pd.DataFrame(differences)
