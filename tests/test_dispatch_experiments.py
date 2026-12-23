"""Recording, censoring and reproducibility tests for dispatch experiments."""
import json
import subprocess
import sys
from dataclasses import replace

import numpy as np
import pandas as pd
import pytest

from sim.dispatch import DispatchResult
from sim.dispatch_experiments import (candidate_snapshot, dispatch_outcomes,
                                      dispatch_trial_metrics, run_dispatch_experiment,
                                      validate_dispatch_protocol)
from sim.harness import SimConfig, Simulation
from sim.robot import Belief


def pilot_config(**overrides):
    cfg = SimConfig(n_trials=2, n_robots=2, sensor_range=30,
                    patrol=False, robot_avoidance=False, target_motion="teleport",
                    relocation_dist="none", query_times=[0.2], query_interval=None,
                    dispatch_replan_on_belief_change=False,
                    dispatch_timeout=0.3, time_limit=1, seed=3)
    return cfg.with_overrides(**overrides)


@pytest.mark.parametrize("overrides", [
    {"query_times": []}, {"query_times": [0, 0.2]}, {"n_targets": 2},
    {"query_interval": 1}, {"dispatch_replan_on_belief_change": True},
    {"target_motion": "carried"}, {"n_trials": 0}, {"query_times": [-1]},
    {"query_times": [float("nan")]}, {"time_limit": 0.5},
])
def test_protocol_rejects_confounding_or_incomplete_setups(overrides):
    with pytest.raises(ValueError):
        validate_dispatch_protocol(pilot_config(**overrides))


def test_snapshot_copies_beliefs_and_records_unavailable_robots():
    sim = Simulation(pilot_config())
    for robot in sim.robots:
        robot.beliefs[0] = Belief(robot.position.copy(), np.eye(2), last_seen=0)
    selected, rows = candidate_snapshot(sim, sim.robots[:1],
                                       {r.id: r.beliefs for r in sim.robots}, sim.targets[0], sim.env)
    original = rows[0]["belief_mean"][:]
    sim.robots[0].beliefs[0].mean[:] = 99
    sim.robots[0].beliefs[0].cov[:] = 99
    assert rows[0]["belief_mean"] == original
    assert rows[0]["belief_cov"] == [[1, 0], [0, 1]]
    assert selected == sim.robots[0].id
    assert rows[1]["eligibility"] == "busy" and not rows[1]["selected"]
    assert not any("true" in key for key in rows[0])


def test_outcomes_separate_rejection_failure_success_and_censoring():
    sim = Simulation(pilot_config())
    sim.t = 5
    sim.dispatcher.results = [
        DispatchResult(0, 0, None, 0, t_end=0, success=False, reason="no_robot_available"),
        DispatchResult(1, 0, 0, 0, t_end=2, success=False, distance_travelled=1, launched=True),
        DispatchResult(2, 0, 0, 0, t_end=3, success=True, distance_travelled=2, launched=True),
        DispatchResult(3, 0, 0, 0, launched=True),
    ]
    outcomes = dispatch_outcomes(sim)
    assert list(outcomes.outcome) == ["rejected", "failure", "success", "unfinished"]
    assert list(outcomes.elapsed) == [0, 2, 3, 5]
    metrics = dispatch_trial_metrics(outcomes)
    assert metrics["n_launched"] == 3 and metrics["n_rejected"] == 1
    assert metrics["n_completed"] == 2 and metrics["n_unfinished"] == 1
    assert metrics["query_success_by_horizon"] == 0.25
    assert metrics["launched_success_by_horizon"] == pytest.approx(1 / 3)
    assert metrics["successful_duration_mean"] == 3


def test_unfinished_dispatch_preserves_actual_distance_so_far():
    sim = Simulation(pilot_config())
    robot = sim.robots[0]
    robot.beliefs[0] = Belief(robot.position.copy())
    result = sim.dispatcher.query_target(sim.targets[0], sim.robots, 0)
    robot.distance_travelled += 1.25
    sim.t = 1
    row = dispatch_outcomes(sim).iloc[0]
    assert row.censored and row.launched and row.distance_travelled == 1.25
    assert result.success is None and np.isnan(result.t_end)


@pytest.mark.parametrize("policy", ["nearest_route", "confidence_constrained"])
def test_experiment_writes_replayable_outputs_and_never_overwrites(tmp_path, policy):
    cfg = pilot_config(output_dir=str(tmp_path), name="first", dispatch_policy=policy)
    first = run_dispatch_experiment(cfg)
    folder = tmp_path / "first"
    manifest = json.loads((folder / "manifest.json").read_text())
    assert manifest["status"] == "complete"
    assert manifest["seeds"] == [3, 4]
    assert "sim/dispatch.py" in manifest["source_sha256"]
    assert "numpy" in manifest["packages"]
    assert manifest["config"]["dispatch_replan_on_belief_change"] is False
    assert manifest["policy"] == policy
    candidates = pd.read_csv(folder / "candidates.csv")
    assert len(candidates) == 4 and candidates.groupby("trial").selected.sum().eq(1).all()
    assert len(json.loads(candidates.iloc[0].belief_mean)) == 2
    assert len(json.loads(candidates.iloc[0].belief_cov)) == 2
    assert candidates.policy.eq(policy).all()
    assert "endpoint_confidence" in candidates and "confidence_fallback" in candidates
    queries = pd.read_csv(folder / "queries.csv")
    assert len(queries) == 2 and queries.launched.all()
    assert queries.policy.eq(policy).all()
    assert queries.selection_reason.eq("shortest_confident_route" if policy == "confidence_constrained"
                                       else "shortest_route").all()
    assert (folder / "summary.csv").exists()
    assert (folder / "trial_000_steps.csv").exists()
    np.testing.assert_array_equal(np.load(folder / "environment_grid.npy"), Simulation(cfg).env.grid)
    with pytest.raises(FileExistsError):
        run_dispatch_experiment(cfg)
    second = run_dispatch_experiment(replace(cfg, name="repeat"))
    pd.testing.assert_frame_equal(first, second)
    pd.testing.assert_frame_equal(candidates, pd.read_csv(tmp_path / "repeat" / "candidates.csv"))


def test_single_configuration_cli_preserves_overrides(tmp_path):
    cfg = pilot_config(output_dir=str(tmp_path), name="unused")
    path = tmp_path / "config.json"
    path.write_text(json.dumps(cfg.to_dict()))
    command = [sys.executable, "-B", "scripts/run_dispatch_experiments.py", "--config", str(path),
               "--trials", "1", "--seed", "12", "--name", "cli_single", "--strategy", "centralized",
               "--policy", "confidence_constrained", "--confidence", "0.6", "--no-use-p-stay"]
    subprocess.run(command, check=True, capture_output=True, text=True)
    manifest = json.loads((tmp_path / "cli_single" / "manifest.json").read_text())
    saved = manifest["config"]
    assert manifest["seeds"] == [12] and saved["n_trials"] == 1
    assert saved["strategy"] == "centralized" and saved["dispatch_policy"] == "confidence_constrained"
    assert saved["dispatch_confidence_threshold"] == 0.6 and saved["dispatch_use_p_stay"] is False
    assert not (tmp_path / "unused").exists()


@pytest.mark.parametrize("arguments, message", [
    (["--trials", "1"], "--config is required"),
    (["--workers", "0"], "--workers must be positive"),
    (["--config", "missing.yaml", "--out", "unused"], "--out and --workers are study options"),
    (["--config", "missing.yaml", "--protocol", "missing.json"], "not allowed with argument"),
])
def test_cli_rejects_mixed_or_incomplete_modes(arguments, message):
    result = subprocess.run([sys.executable, "-B", "scripts/run_dispatch_experiments.py", *arguments],
                            capture_output=True, text=True)
    assert result.returncode == 2 and message in result.stderr
