"""Sensitivity check for team localisation (report, Section IV-C).

The headline metric scores a robot with no belief at the building centre, so a team can
"localise" a target that happens to sit near the centre without anyone having seen it.
This script re-runs the 50 headline seeds (normal operation) and rescores team
localisation requiring every active robot to hold a valid belief at the qualifying step.

Run from the repository root:

    python3 report/rescore_valid_beliefs.py              # 50 seeds, all cores
    python3 report/rescore_valid_beliefs.py --seeds 5    # quick check

Prints, per strategy, the number of successful trials and the mean time to team
localisation (successful trials only) under the original and the stricter rule.
"""
import argparse
import os
import sys
from multiprocessing import Pool

import numpy as np
import pandas as pd

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
os.chdir(ROOT)                                # the run scripts use repository-relative paths

import run_paper_experiments as rpe           # noqa: E402  (same configs as the headline runs)
from sim.harness import Simulation, load_environment  # noqa: E402
from sim.metrics import eval_error_column     # noqa: E402

STRATEGIES = ["independent", "centralized", "decentralized"]
THRESHOLD = 1.0                               # m, as in the headline metric


def first_time(df, require_belief):
    """First time every active robot is within THRESHOLD of the target (NaN if never)."""
    d = df.assign(_e=eval_error_column(df)).dropna(subset=["_e"])
    ok = d["_e"] <= THRESHOLD
    if require_belief:
        ok &= d["has_belief"].astype(bool)
    all_ok = ok.groupby(d["t"]).all()
    hits = all_ok[all_ok]
    return float(hits.index.min()) if len(hits) else np.nan


def run(job):
    strategy, seed = job
    cfg = rpe._config(strategy, {})
    sim = Simulation(cfg, seed=seed, env=load_environment(cfg))
    sim.run()
    df = sim.step_dataframe()
    return {"strategy": strategy, "seed": seed,
            "t_original": first_time(df, False), "t_valid": first_time(df, True)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=50)
    ap.add_argument("--workers", type=int, default=os.cpu_count())
    a = ap.parse_args()
    jobs = [(s, seed) for s in STRATEGIES for seed in range(a.seeds)]
    with Pool(a.workers) as pool:
        df = pd.DataFrame(pool.map(run, jobs, chunksize=1))
    rows = []
    for s, d in df.groupby("strategy", sort=False):
        for rule in ("original", "valid"):
            t = d[f"t_{rule}"]
            rows.append({"strategy": s, "rule": rule, "success": f"{t.notna().sum()}/{len(t)}",
                         "mean time (s)": round(t.mean(), 1)})
    print(pd.DataFrame(rows).to_string(index=False))


if __name__ == "__main__":
    main()
