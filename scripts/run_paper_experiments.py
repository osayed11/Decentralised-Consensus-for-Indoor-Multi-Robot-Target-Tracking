#!/usr/bin/env python3
"""Experiments for the report: headline comparison, range / team-size / packet-loss
sweeps, line-of-sight, multiple targets, calibration and an error-over-time
series around a server crash.  Every run is paired by seed.

  python3 scripts/run_paper_experiments.py --list
  python3 scripts/run_paper_experiments.py --experiments headline,range --seeds 20
  python3 scripts/run_paper_experiments.py                    # all experiments, default seeds

Writes ``results/paper/<experiment>.csv`` (one row per run) and, for ``series``,
``results/paper/series.csv`` (team mean error per second around the crash).
Existing files are overwritten.  Use scripts/make_figures.py to plot them.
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
from sim.metrics import per_step

BASE = "sim/configs/default.yaml"
# "centralized" is the strongest comparator: the same empty-check rule as ours.
# "centralized_clear" is the original rule (clear the estimate on any empty check).
STRATS = {"independent": ("independent", {}),
          "centralized": ("centralized", {"absence_update": "truncate"}),
          "centralized_clear": ("centralized", {}),
          "kcf": ("kcf", {}),
          "decentralized": ("decentralized", {}),
          "decentralized_open": ("decentralized", {"defence": False}),
          "decentralized_p0.5": ("decentralized", {"broadcast_period": 0.5}),
          "decentralized_p1": ("decentralized", {"broadcast_period": 1.0}),
          "decentralized_p2": ("decentralized", {"broadcast_period": 2.0}),
          "decentralized_p5": ("decentralized", {"broadcast_period": 5.0})}
MAIN = ["independent", "centralized", "decentralized"]
CRASH = {"coordinator_failure_time": 100.0, "failure_window_after": 200.0}

# name -> (conditions, strategies, default seeds).  A condition is (label, overrides).
EXPERIMENTS = {
    "headline": ([("default", {}), ("server_crash", CRASH), ("teleport", {"target_motion": "teleport"})],
                 MAIN + ["centralized_clear", "kcf"], 50),
    "range": ([(f"{rc:g}", {"comm_range": rc}) for rc in (4, 6, 8, 10, 15)], MAIN + ["kcf"], 20),
    "teamsize": ([(str(n), {"n_robots": n}) for n in (3, 5, 8, 10)], MAIN + ["kcf"], 20),
    "loss": ([(f"{p:g}", {"packet_loss_prob": p}) for p in (0.0, 0.1, 0.2, 0.4, 0.6)], MAIN, 20),
    "los": ([("default_los", {"use_line_of_sight": True}),
             ("server_crash_los", dict(CRASH, use_line_of_sight=True))], MAIN, 20),
    "multitarget": ([("2", {"n_targets": 2}), ("3", {"n_targets": 3})], MAIN, 10),
    "carryspeed": ([("0.6", {"carry_speed": 0.6}), ("1.2", {"carry_speed": 1.2}), ("2.4", {"carry_speed": 2.4}),
                    ("teleport", {"target_motion": "teleport"})], MAIN, 20),
    # one compromised robot (the last) fabricates a relocation from t = 60; its own error is not scored.
    # "clean" has the same robots, the attack never starts.
    "adversarial": ([("clean_4", {"n_robots": 4, "n_spoofers": 1, "spoof_start": 1e9}),
                     ("spoof_4", {"n_robots": 4, "n_spoofers": 1}),
                     ("clean_6", {"n_robots": 6, "n_spoofers": 1, "spoof_start": 1e9}),
                     ("spoof_6", {"n_robots": 6, "n_spoofers": 1}),
                     ("spoof_6_range10", {"n_robots": 6, "n_spoofers": 1, "comm_range": 10.0})],
                    ["independent", "centralized", "decentralized_open", "decentralized"], 20),
    "gating": ([(f"p{p:g}_c{c}", {"kw": {"gate_prob": p, "confirm": c}})
                for c in (1, 3) for p in (0.5, 0.8, 0.9, 0.95, 0.99, 0.999, 0.9999)],
               ["independent", "decentralized"], 20),
    "rate": ([("default", {}), ("teamsize8", {"n_robots": 8})],
             ["independent", "centralized", "decentralized", "decentralized_p0.5", "decentralized_p1",
              "decentralized_p2", "decentralized_p5"], 20),
}
METRICS = ["rmse_mean", "rmse_worst", "frac_robots_localised", "time_all_localised", "search_success_all",
           "reloc_err_mean", "reloc_time_all", "reloc_found_all", "n_moves_scored",
           "coordinator_failure_err_before", "coordinator_failure_err_after",
           "nees_mean", "nees_median", "nees_frac_in_95", "mix_cov_pred", "mix_cov_obs", "mix_ece", "mix_logscore",
           "n_neighbours_ignored", "gate_decisions", "gate_false_outlier_rate", "gate_false_reset_rate", "gate_missed_rate", "gate_missed_small_rate",
           "messages_sent", "messages_delivered", "bytes_sent", "n_neighbour_resets", "n_neighbour_absences"]


def _config(strategy: str, overrides: dict) -> SimConfig:
    strat, kw = STRATS[strategy]
    overrides = dict(overrides)
    kw = dict(kw, **overrides.pop("kw", {}))      # "kw": strategy options set by the condition
    return SimConfig.from_file(BASE).with_overrides(strategy=strat, strategy_kwargs=kw,
                                                    query_interval=None, query_times=[], **overrides)


def _run(job):
    experiment, label, strategy, seed, overrides = job
    cfg = _config(strategy, overrides)
    t0 = time.time()
    sim = Simulation(cfg, seed=seed, env=load_environment(cfg))
    sim.run()
    m = sim.summary()
    row = {"experiment": experiment, "condition": label, "strategy": strategy, "seed": seed,
           "sec": time.time() - t0}
    row.update({k: m.get(k, np.nan) for k in METRICS})
    return row


def _run_series(job):
    strategy, seed = job
    cfg = _config(strategy, CRASH)
    sim = Simulation(cfg, seed=seed, env=load_environment(cfg))
    sim.run()
    steps = per_step(sim.step_dataframe())
    steps = steps.assign(sec=np.floor(steps["t"]))
    g = steps.groupby("sec")["mean"].mean().reset_index()
    g["strategy"], g["seed"] = strategy, seed
    return g


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--experiments", default=",".join(list(EXPERIMENTS) + ["series"]))
    ap.add_argument("--seeds", type=int, default=None, help="override the per-experiment seed count")
    ap.add_argument("--out", default="results/paper")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()
    if args.list:
        for name, (conds, strats, n) in EXPERIMENTS.items():
            print(f"{name:12s} {len(conds)} conditions x {len(strats)} strategies x {n} seeds")
        print("series       3 strategies x 20 seeds (error per second around a server crash at t=100)")
        return
    names = args.experiments.split(",")
    bad = [n for n in names if n not in EXPERIMENTS and n != "series"]
    if bad:
        sys.exit(f"unknown experiment: {bad}")
    os.makedirs(args.out, exist_ok=True)
    with Pool(args.workers) as pool:
        for name in names:
            t0 = time.time()
            if name == "series":
                n = args.seeds or 20
                jobs = [(s, seed) for s in STRATS for seed in range(n)]
                df = pd.concat(pool.map(_run_series, jobs, chunksize=1), ignore_index=True)
                df.to_csv(os.path.join(args.out, "series.csv"), index=False)
            else:
                conds, strats, n = EXPERIMENTS[name]
                n = args.seeds or n
                jobs = [(name, label, s, seed, ov) for label, ov in conds for s in strats for seed in range(n)]
                rows = list(pool.imap_unordered(_run, jobs, chunksize=1))
                df = pd.DataFrame(rows)
                order = {label: i for i, (label, _) in enumerate(conds)}
                df = df.sort_values(["condition", "strategy", "seed"], key=lambda c: c.map(order) if c.name == "condition" else c)
                df.to_csv(os.path.join(args.out, f"{name}.csv"), index=False)
            print(f"{name}: {len(jobs)} runs in {time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
    main()
