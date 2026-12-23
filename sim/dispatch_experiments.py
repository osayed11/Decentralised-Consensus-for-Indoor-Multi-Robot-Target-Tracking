"""Single-query dispatch experiments using the shared simulator and metrics.

Query snapshots contain only information available to selection. Ground truth
is used by the existing dispatcher to judge outcomes. Trials, not query rows
or time steps, are the independent units for summary statistics.
"""
from __future__ import annotations

import hashlib
import json
import platform
import subprocess
import sys
from dataclasses import asdict, replace
from datetime import datetime, timezone
from importlib.metadata import version
from pathlib import Path

import numpy as np
import pandas as pd

from .dispatch_selection import DispatchSelectionPolicy, CandidateScore
from .harness import SimConfig, Simulation, aggregate, load_environment


def candidate_snapshot(sim, robots, beliefs, target, env, decision=None):
    """Copy query-time data and the actual policy's decision diagnostics."""
    policy = DispatchSelectionPolicy(sim.cfg.dispatch_policy, sim.cfg.dispatch_success_radius,
                                     sim.cfg.dispatch_confidence_threshold, sim.cfg.dispatch_use_p_stay)
    decision = decision if decision is not None else policy.decide(robots, beliefs, target, env)
    scores = {s.robot_id: s for s in decision.candidates}
    rows = []
    for robot in sim.robots:
        belief = beliefs.get(robot.id, {}).get(target.id)
        score = scores.get(robot.id)
        if score is None:
            score = CandidateScore(robot.id, "robot_failed" if robot.failed else "busy")
        status = score.eligibility
        row = dict(query_id=len(sim.dispatcher.results), t=sim.t, target_id=target.id,
                   robot_id=robot.id, robot_x=float(robot.position[0]),
                   robot_y=float(robot.position[1]), eligibility=status,
                   selected=robot.id == decision.robot_id, policy=decision.policy,
                   planned_path_length=score.planned_path_length,
                   endpoint_x=score.endpoint[0] if score.endpoint is not None else np.nan,
                   endpoint_y=score.endpoint[1] if score.endpoint is not None else np.nan,
                   endpoint_confidence=score.confidence, confidence_status=score.confidence_status,
                   meets_confidence=score.meets_confidence,
                   confidence_threshold=decision.threshold,
                   use_p_stay=policy.use_p_stay,
                   success_radius=sim.cfg.dispatch_success_radius,
                   arrival_tolerance=robot.waypoint_tol,
                   selection_reason=decision.reason, confidence_fallback=decision.fallback)
        # Lists are copied now and serialised into JSON-valued CSV cells.
        row.update(belief_mean=None if belief is None or belief.mean is None
                   else np.asarray(belief.mean).tolist(),
                   belief_cov=None if belief is None or belief.cov is None
                   else np.asarray(belief.cov).tolist(),
                   timestamp=belief.timestamp if belief is not None else None,
                   last_seen=belief.last_seen if belief is not None else None,
                   p_stay=belief.p_stay if belief is not None else None)
        rows.append(row)
    return decision.robot_id, rows


class RecordedDispatchSelector:
    """Record an existing simulator policy without replacing its decision logic."""
    def __init__(self, sim, rows):
        self.sim, self.rows = sim, rows
        self.selector = sim.dispatcher.selector
        self.last_decision = None
        self.evaluations = {}

    def __call__(self, robots, beliefs, target, env):
        selected = self.selector(robots, beliefs, target, env)
        self.last_decision = self.selector.last_decision
        _, rows = candidate_snapshot(self.sim, robots, beliefs, target, env, self.last_decision)
        self.rows.extend(rows)
        # Offline scoring only, after selection. Never passed to the policy.
        chosen = next((r for r in rows if r["selected"]), None)
        if chosen is not None:
            self.evaluations[len(self.sim.dispatcher.results)] = dict(
                endpoint_x=chosen["endpoint_x"], endpoint_y=chosen["endpoint_y"],
                query_true_x=float(target.position[0]), query_true_y=float(target.position[1]))
        return selected


def dispatch_outcomes(sim):
    """Keep rejected, launched, completed and horizon-censored queries distinct."""
    active = sim.dispatcher.active
    rows = []
    for result in sim.dispatcher.results:
        launched = result.launched
        censored = result.success is None
        row = asdict(result)
        row.update(launched=bool(launched),
                   censored=censored,
                   outcome="unfinished" if censored else
                   "rejected" if not launched else
                   "success" if result.success else "failure",
                   elapsed=(sim.t if censored else result.t_end) - result.t_start)
        if censored and result.target_id in active:
            dispatch = active[result.target_id]
            robot = next(r for r in sim.robots if r.id == result.robot_id)
            start = dispatch.start_distance          # scalar (single robot) or per-robot dict (search)
            if isinstance(start, dict):
                start = start.get(robot.id, robot.distance_travelled)
            row["distance_travelled"] = robot.distance_travelled - start
        rows.append(row)
    return pd.DataFrame(rows)


def dispatch_trial_metrics(outcomes):
    """One query per trial; unconditional success includes rejection/censoring."""
    launched = outcomes[outcomes.launched]
    successful = outcomes[outcomes.outcome == "success"]
    return dict(n_queries_issued=len(outcomes), n_launched=len(launched),
                n_rejected=int((outcomes.outcome == "rejected").sum()),
                n_completed=int((outcomes.launched & ~outcomes.censored).sum()),
                n_unfinished=int(outcomes.censored.sum()),
                n_successful=len(successful),
                n_confidence_fallback=int(outcomes.confidence_fallback.sum()),
                query_success_by_horizon=float(len(successful) / len(outcomes)),
                launched_success_by_horizon=float(len(successful) / len(launched))
                if len(launched) else np.nan,
                successful_duration_mean=float(successful.elapsed.mean()),
                launched_elapsed_mean=float(launched.elapsed.mean()),
                launched_distance_mean=float(launched.distance_travelled.mean()))


def experiment_manifest(cfg, seeds, root):
    def git(*args):
        try:
            return subprocess.check_output(["git", *args], cwd=root, text=True,
                                           stderr=subprocess.DEVNULL).strip()
        except (OSError, subprocess.CalledProcessError):
            return None

    files = sorted(set(root.glob("*.py")) | set(root.glob("scripts/*.py")) | set(root.glob("sim/**/*.py")) |
                   set(root.glob("sim/configs/*.yaml")) | set(root.glob("sim/configs/*.json")) |
                   set(root.glob("docs/dispatch*.md")) | set(root.glob("tests/*.py")) |
                   {root / "README.md"})
    hashes = {p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in files if p.is_file()}
    if cfg.floor_plan:
        path = Path(cfg.floor_plan)
        hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    return dict(schema_version=2, status="running", created_utc=datetime.now(timezone.utc).isoformat(),
                policy=cfg.dispatch_policy, protocol="single query; fixed goal; stationary target during dispatch",
                seeds=list(seeds), config=cfg.to_dict(),
                python=sys.version, executable=sys.executable, platform=platform.platform(),
                packages={p: version(p) for p in ("numpy", "pandas", "networkx", "matplotlib", "PyYAML")},
                git_commit=git("rev-parse", "HEAD"), git_branch=git("branch", "--show-current"),
                git_status=git("status", "--porcelain"), source_sha256=hashes,
                intervals="summary.csv uses mean +/- 1.96 * sample SD / sqrt(n); approximate, pilot only",
                notes="Success means physical proximity under the existing simulator rule; unfinished queries remain censored.")


def validate_dispatch_protocol(cfg):
    if cfg.n_targets != 1 or len(cfg.query_times) != 1 or cfg.query_interval is not None:
        raise ValueError("dispatch experiment requires one target and one explicit query")
    if cfg.dispatch_replan_on_belief_change or cfg.independent_tracking:
        raise ValueError("dispatch experiment requires fixed goals and shared patrol navigation")
    if cfg.target_motion != "teleport":
        raise ValueError("use teleport motion so pausing holds the target stationary during dispatch")
    if cfg.dt <= 0 or cfg.n_trials < 1 or cfg.dispatch_timeout <= 0:
        raise ValueError("dt, n_trials and dispatch_timeout must be positive")
    query = cfg.query_times[0]
    if not np.isfinite(query) or query < 0 or query + cfg.dt + cfg.dispatch_timeout >= cfg.time_limit:
        raise ValueError("leave a full dispatch timeout plus one step after the query")


def selection_study_config(cfg):
    """This study compares single-robot selection policies (``dispatch_policy``), so it always
    runs single-robot dispatch; the simulator default (cooperative search) sends every robot
    and has no selection to compare. Protocols are compared in scripts/run_dispatch_comparison.py."""
    return cfg if cfg.dispatch_mode == "global" else replace(cfg, dispatch_mode="global")


def run_dispatch_experiment(cfg, save_histories=True, verbose=True):
    """Write a new experiment directory; never overwrite an existing run."""
    cfg = selection_study_config(cfg)
    validate_dispatch_protocol(cfg)
    root = Path(__file__).resolve().parents[1]
    seeds = range(cfg.seed, cfg.seed + cfg.n_trials)
    manifest = experiment_manifest(cfg, seeds, root)
    env = load_environment(cfg)
    manifest["environment_grid_sha256"] = hashlib.sha256(env.grid.tobytes()).hexdigest()
    output = Path(cfg.output_dir) / cfg.name
    output.mkdir(parents=True, exist_ok=False)
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    (output / "config.json").write_text(json.dumps(cfg.to_dict(), indent=2), encoding="utf-8")
    np.save(output / "environment_grid.npy", env.grid)
    trial_rows, query_rows, candidate_rows = [], [], []
    for trial, seed in enumerate(seeds):
        sim = Simulation(cfg, seed=seed, env=env)
        candidates = []

        sim.dispatcher.selector = RecordedDispatchSelector(sim, candidates)
        sim.run()
        outcomes = dispatch_outcomes(sim)
        outcomes["dispatch_budget"] = cfg.dispatch_timeout
        for index, row in outcomes.iterrows():
            evaluation = sim.dispatcher.selector.evaluations.get(row.query_id)
            if evaluation is not None:
                for key, value in evaluation.items():
                    outcomes.loc[index, key] = value
                endpoint = np.array([evaluation["endpoint_x"], evaluation["endpoint_y"]])
                truth = np.array([evaluation["query_true_x"], evaluation["query_true_y"]])
                outcomes.loc[index, "endpoint_within_capture"] = bool(np.linalg.norm(endpoint - truth) <= cfg.dispatch_success_radius)
                outcomes.loc[index, "success_away_from_endpoint"] = bool(
                    row.outcome == "success" and np.linalg.norm(endpoint - [row.final_robot_x, row.final_robot_y]) > cfg.dispatch_success_radius)
        if len(outcomes) != 1:
            raise RuntimeError("protocol did not issue exactly one query")
        outcomes.insert(0, "seed", seed)
        outcomes.insert(0, "trial", trial)
        outcomes.insert(0, "strategy", cfg.strategy)
        outcomes.to_csv(output / f"trial_{trial:03d}_dispatch.csv", index=False)
        if save_histories:
            sim.step_dataframe().to_csv(output / f"trial_{trial:03d}_steps.csv", index=False)
        sim.events_dataframe().to_csv(output / f"trial_{trial:03d}_events.csv", index=False)
        query_rows.extend(outcomes.to_dict("records"))
        candidate_rows.extend(dict(strategy=cfg.strategy, trial=trial, seed=seed, **row) for row in candidates)
        trial_rows.append(dict(sim.summary(), trial=trial, policy=cfg.dispatch_policy,
                               **dispatch_trial_metrics(outcomes)))
        if verbose:
            print(f"trial {trial}: seed={seed}, outcome={outcomes.iloc[0].outcome}")
    trials = pd.DataFrame(trial_rows)
    trials.to_csv(output / "trials.csv", index=False)
    aggregate(trials).to_csv(output / "summary.csv")
    pd.DataFrame(query_rows).to_csv(output / "queries.csv", index=False)
    candidates = pd.DataFrame(candidate_rows)
    for column in ("belief_mean", "belief_cov"):
        candidates[column] = candidates[column].map(json.dumps)
    candidates.to_csv(output / "candidates.csv", index=False)
    manifest.update(status="complete", finished_utc=datetime.now(timezone.utc).isoformat())
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return trials
