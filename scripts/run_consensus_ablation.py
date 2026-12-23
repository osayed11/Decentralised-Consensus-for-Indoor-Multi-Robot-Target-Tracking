#!/usr/bin/env python3
"""Consensus ablation: every strategy / consensus variant on several scenarios,
paired by seed (the same seed gives the same target moves in every run).

Examples
--------
  python3 scripts/run_consensus_ablation.py --seeds 20
  python3 scripts/run_consensus_ablation.py --seeds 5 --scenarios default,large_team --variants full,no_trust
  python3 scripts/run_consensus_ablation.py --scenarios robustness --variants independent,centralized,full \
      --out results/robustness
  python3 scripts/run_consensus_ablation.py --report results/consensus_ablation/runs.csv   # re-print only

Writes ``<out>/runs.csv`` (one row per run) and ``<out>/paired.csv`` (paired
differences from the full method, mean and 95% CI over seeds).
"""
import os as _os, sys as _sys  # put the repository root on the path
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import argparse
import os
import sys
import time
from multiprocessing import Pool

import numpy as np
import pandas as pd

from sim.harness import SimConfig, Simulation, load_environment

# scenario name -> config overrides (on top of sim/configs/default.yaml, queries off)
SCENARIOS = {
    "default": {},
    "large_team": {"n_robots": 8},
    "frequent_moves": {"relocation_min": 15.0, "relocation_max": 40.0},
    "harsh_comms": {"comm_range": 4.0, "packet_loss_prob": 0.3},
    "teleport": {"target_motion": "teleport"},
    # robustness: failures at a fixed time so every method is hit at the same moment;
    # failure_window_after covers the rest of the run (or the outage)
    "server_crash": {"coordinator_failure_time": 100.0, "failure_window_after": 200.0},
    "server_outage": {"coordinator_failure_time": 100.0, "coordinator_downtime": 60.0,
                      "failure_window_after": 60.0},
    "robot_crash": {"n_robots": 5, "robot_failures": {0: 100.0, 1: 100.0}, "failure_window_after": 200.0},
}
ABLATION_SCENARIOS = ["default", "large_team", "frequent_moves", "harsh_comms", "teleport"]
ROBUSTNESS_SCENARIOS = ["server_crash", "server_outage", "robot_crash"]

# variant name -> (strategy, strategy_kwargs)
VARIANTS = {
    "independent": ("independent", {}),
    "centralized": ("centralized", {"absence_update": "truncate"}),   # same empty-check rule as ours
    "centralized_clear": ("centralized", {}),                         # the original rule
    "kcf": ("kcf", {}),
    "full": ("decentralized", {}),
    "no_defence": ("decentralized", {"defence": False}),
    "no_trust": ("decentralized", {"weighting": "none"}),
    "hard_gate": ("decentralized", {"weighting": "hard"}),
    "literal_icf": ("decentralized", {"engine": "icf"}),
    "ci": ("decentralized", {"engine": "ci"}),
    "no_absence": ("decentralized", {"share_absence": False}),
    "no_trust_no_absence": ("decentralized", {"weighting": "none", "share_absence": False}),
    "absence_clear": ("decentralized", {"absence_update": "clear"}),
    "absence_mass": ("decentralized", {"absence_keep": "mass"}),
    "no_velocity_fix": ("decentralized", {"share_velocity": False, "advance_sightings": False,
                                          "keep_velocity_correlation": False}),
    "no_velocity_correlation": ("decentralized", {"keep_velocity_correlation": False}),
}

METRICS = ["rmse_mean", "time_all_localised", "reloc_err_mean", "reloc_time_any", "reloc_time_all",
           "reloc_found_all", "n_moves_scored", "n_relocation_resets", "n_neighbour_resets",
           "n_neighbour_absences", "n_neighbour_truncations", "messages_sent",
           "coordinator_failure_err_before", "coordinator_failure_err_after", "coordinator_failure_increase",
           "robot_failure_err_before", "robot_failure_err_after", "robot_failure_increase"]
HEADLINE = ["rmse_mean", "reloc_err_mean", "reloc_time_all", "coordinator_failure_err_after",
            "robot_failure_err_after"]


def _run(job):
    scenario, variant, seed, base_path = job
    strategy, kwargs = VARIANTS[variant]
    cfg = SimConfig.from_file(base_path).with_overrides(
        strategy=strategy, strategy_kwargs=dict(kwargs), query_interval=None, query_times=[],
        **SCENARIOS[scenario])
    t0 = time.time()
    sim = Simulation(cfg, seed=seed, env=load_environment(cfg))
    sim.run()
    m = sim.summary()
    row = {"scenario": scenario, "variant": variant, "seed": seed, "sec": time.time() - t0}
    row.update({k: m.get(k, np.nan) for k in METRICS})
    return row


def paired(runs: pd.DataFrame, ref: str = "full") -> pd.DataFrame:
    """Per scenario and variant: mean of (variant - ref) over seeds, with 95% CI."""
    out = []
    for scen, d in runs.groupby("scenario", sort=False):
        for metric in HEADLINE:
            p = d.pivot(index="seed", columns="variant", values=metric)
            if ref not in p:
                continue
            for v in p.columns:
                diff = (p[v] - p[ref]).dropna()
                n = len(diff)
                if n == 0:
                    continue
                ci = 1.96 * diff.std(ddof=1) / np.sqrt(n) if n > 1 else np.nan
                out.append({"scenario": scen, "metric": metric, "variant": v, "n": n,
                            "ref_mean": p[ref].mean(), "diff": diff.mean(), "ci95": ci,
                            "significant": bool(n > 1 and abs(diff.mean()) > ci)})
    return pd.DataFrame(out)


def report(runs: pd.DataFrame) -> pd.DataFrame:
    order = [v for v in VARIANTS if v in set(runs["variant"])]
    means = runs.groupby(["scenario", "variant"], sort=False)[METRICS].mean()
    for scen in dict.fromkeys(runs["scenario"]):
        print(f"\n=== {scen} ===")
        print(means.loc[scen].reindex(order).round(2).to_string())
    pr = paired(runs)
    if not pr.empty:
        print("\npaired difference from the full method (mean ± 95% CI over seeds; * = significant)")
        for (scen, metric), d in pr.groupby(["scenario", "metric"], sort=False):
            cells = [f"{r.variant} {r.diff:+.2f}±{r.ci95:.2f}{'*' if r.significant else ''}"
                     for r in d.itertuples() if r.variant != "full"]
            print(f"  {scen:15s} {metric:15s} " + "  ".join(cells))
    return pr


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--first-seed", type=int, default=0)
    ap.add_argument("--scenarios", default=",".join(ABLATION_SCENARIOS),
                    help="comma list, or 'ablation' / 'robustness' / 'all'")
    ap.add_argument("--variants", default=",".join(VARIANTS))
    ap.add_argument("--config", default="sim/configs/default.yaml")
    ap.add_argument("--out", default="results/consensus_ablation")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--report", default=None, help="only print the report for an existing runs.csv")
    args = ap.parse_args()

    if args.report:
        report(pd.read_csv(args.report))
        return

    groups = {"ablation": ABLATION_SCENARIOS, "robustness": ROBUSTNESS_SCENARIOS, "all": list(SCENARIOS)}
    scenarios = groups.get(args.scenarios, args.scenarios.split(","))
    variants = args.variants.split(",")
    bad = [s for s in scenarios if s not in SCENARIOS] + [v for v in variants if v not in VARIANTS]
    if bad:
        sys.exit(f"unknown scenario/variant: {bad}")
    seeds = range(args.first_seed, args.first_seed + args.seeds)
    jobs = [(s, v, seed, args.config) for s in scenarios for v in variants for seed in seeds]
    print(f"{len(jobs)} runs", flush=True)
    t0, rows = time.time(), []
    with Pool(args.workers) as pool:
        for i, row in enumerate(pool.imap_unordered(_run, jobs), 1):
            rows.append(row)
            if i % max(1, len(jobs) // 20) == 0 or i == len(jobs):
                print(f"  {i}/{len(jobs)}  ({time.time() - t0:.0f}s)", flush=True)
    runs = pd.DataFrame(rows)
    runs["scenario"] = pd.Categorical(runs["scenario"], scenarios, ordered=True)
    runs = runs.sort_values(["scenario", "variant", "seed"])
    runs["scenario"] = runs["scenario"].astype(str)
    os.makedirs(args.out, exist_ok=True)
    runs.to_csv(os.path.join(args.out, "runs.csv"), index=False)
    pr = report(runs)
    pr.to_csv(os.path.join(args.out, "paired.csv"), index=False)


if __name__ == "__main__":
    main()
