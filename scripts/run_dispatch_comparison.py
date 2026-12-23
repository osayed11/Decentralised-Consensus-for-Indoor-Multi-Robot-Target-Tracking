"""Compare dispatch protocols on the same seeds (paired).

Protocols (``dispatch_mode``; see sim/dispatch_allocation.py, sim/dispatch_search.py):
  global          the original dispatcher: reads every robot's belief instantly, sends the
                  nearest route, fails if the target is not at the belief
  auction         decentralised contract-net: flooded call for bids, nearest own belief wins
  hungarian       centralised: optimal assignment on the server's beliefs (server must be up)
  search          ours: query-time cooperative search (cleared-map CRDT, claims, hand-off)
  search_solo     ablation: the entry robot searches alone (no flooding, no sharing)
  search_nomaps   ablation: helpers and claims, but no cleared-map exchange
  search_noclaims ablation: helpers and maps, but no claims
  search_notakeover ablation: nobody resumes the search if the chaser fails

Condition chaser_crash: the robot responsible for the query (the dispatched robot, or
the search's chaser once one has seen the target) crashes 2 s after taking it on.

Usage:
  python3 scripts/run_dispatch_comparison.py --seeds 40
  python3 scripts/run_dispatch_comparison.py --seeds 5 --conditions default --protocols global,search
  python3 scripts/run_dispatch_comparison.py --report results/dispatch_comparison/runs.csv
"""
import os as _os, sys as _sys  # put the repository root on the path
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import argparse
import os
import time
from multiprocessing import Pool

import numpy as np
import pandas as pd

from sim.harness import SimConfig, Simulation

BASE = "sim/configs/dispatch_pilot.yaml"
COMMON = dict(n_robots=4, n_targets=1, query_times=[100.0], time_limit=165.0, dispatch_timeout=60.0)

PROTOCOLS = {
    "global": ("decentralized", {"dispatch_mode": "global"}),
    "auction": ("decentralized", {"dispatch_mode": "auction"}),
    "hungarian": ("centralized", {"dispatch_mode": "hungarian"}),
    "search": ("decentralized", {"dispatch_mode": "search"}),
    "search_solo": ("decentralized", {"dispatch_mode": "search", "search_options": {"helpers": False, "share_maps": False, "claims": False}}),
    "search_nomaps": ("decentralized", {"dispatch_mode": "search", "search_options": {"share_maps": False}}),
    "search_noclaims": ("decentralized", {"dispatch_mode": "search", "search_options": {"claims": False}}),
    "search_notakeover": ("decentralized", {"dispatch_mode": "search", "search_options": {"found_ttl": 1e9}}),
}

CONDITIONS = {
    "default": {},
    "loss_30": {"packet_loss_prob": 0.3},
    "range_4": {"comm_range": 4.0},
    "server_crash": {"coordinator_failure_time": 50.0},
    "frequent_moves": {"relocation_min": 15.0, "relocation_max": 45.0},
    "chaser_crash": {},
}
CRASH_AFTER = {"chaser_crash": 2.0}       # s after a robot takes the query on


def responsible(sim):
    """Robot currently carrying the query: the dispatched robot, or the search's chaser."""
    for a in sim.dispatcher.active.values():
        rid = getattr(a, "chaser", None) if hasattr(a, "chaser") else a.robot.id
        if rid is not None:
            return rid
    return None


def crash_responsible(delay):
    seen = {}
    def callback(sim):
        if seen.get("done"):
            return
        rid = responsible(sim)
        if rid is None:
            return
        t0 = seen.setdefault(rid, sim.t)
        if sim.t - t0 >= delay:
            robot = next(r for r in sim.robots if r.id == rid)
            robot.fail(sim.t)
            seen["done"] = True
    return callback


def run(job):
    protocol, condition, seed = job
    strategy, extra = PROTOCOLS[protocol]
    cfg = SimConfig.from_file(BASE).with_overrides(strategy=strategy, seed=seed, **COMMON,
                                                   **CONDITIONS[condition], **extra)
    t0 = time.time()
    sim = Simulation(cfg)
    sim.run(callback=crash_responsible(CRASH_AFTER[condition]) if condition in CRASH_AFTER else None)
    res = sim.dispatcher.results[0] if sim.dispatcher.results else None
    search_bytes = sum(r.payload_size for r in sim.comm.log if r.t >= 100.0)
    row = {"protocol": protocol, "condition": condition, "seed": seed, "sec": time.time() - t0,
           "success": float(bool(res and res.success)), "reason": res.reason if res else "no_query",
           "time_to_success": (res.t_end - res.t_start) if res and res.success else np.nan,
           "belief_error": res.belief_error_at_dispatch if res else np.nan,
           "participants": res.n_bidders if res else 0,
           "bytes_after_query": search_bytes,
           "selection_reason": res.selection_reason if res else ""}
    return row


def ci(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    return 1.96 * x.std(ddof=1) / np.sqrt(len(x)) if len(x) > 1 else np.nan


def report(df: pd.DataFrame) -> str:
    out = []
    t = df.groupby(["condition", "protocol"], sort=False).agg(
        success=("success", "mean"), time_to_success=("time_to_success", "mean"),
        kB_after_query=("bytes_after_query", lambda v: np.nanmean(v) / 1e3), n=("seed", "count")).round(3)
    out.append("success rate and mean time to success (s) by condition\n\n" + t.reset_index().to_markdown(index=False))
    rows = []
    for cond, d in df.groupby("condition", sort=False):
        w = d.pivot(index="seed", columns="protocol", values="success")
        if "search" not in w:
            continue
        for p in w.columns:
            if p == "search":
                continue
            x = (w["search"] - w[p]).dropna()
            rows.append({"condition": cond, "vs": p, "search - other": f"{x.mean():+.3f} ± {ci(x):.3f}"
                         + ("*" if abs(x.mean()) > ci(x) else "")})
    out.append("paired success difference, search minus each protocol (* = 95% CI excludes 0)\n\n"
               + pd.DataFrame(rows).to_markdown(index=False))
    return "\n\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=40)
    ap.add_argument("--conditions", default=",".join(CONDITIONS))
    ap.add_argument("--protocols", default=",".join(PROTOCOLS))
    ap.add_argument("--workers", type=int, default=os.cpu_count())
    ap.add_argument("--out", default="results/dispatch_comparison")
    ap.add_argument("--report", default=None, help="only print the report for an existing runs.csv")
    a = ap.parse_args()
    if a.report:
        print(report(pd.read_csv(a.report)))
        return
    jobs = [(p, c, s) for c in a.conditions.split(",") for p in a.protocols.split(",") for s in range(a.seeds)]
    t0 = time.time()
    with Pool(a.workers) as pool:
        rows = pool.map(run, jobs, chunksize=1)
    df = pd.DataFrame(rows)
    os.makedirs(a.out, exist_ok=True)
    df.to_csv(os.path.join(a.out, "runs.csv"), index=False)
    text = report(df)
    with open(os.path.join(a.out, "report.md"), "w") as f:
        f.write(text + "\n")
    print(text)
    print(f"\n{len(jobs)} runs in {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
