import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from sim.dispatch_analysis import bootstrap_mean, paired_binary_interval, wilson


def test_paper_export_preserves_numbers_and_copies_only_selected_figures(tmp_path):
    from scripts.make_dispatch_figures import export_paper_results
    source, destination = tmp_path / "study", tmp_path / "paper"
    (source / "figures").mkdir(parents=True)
    pd.DataFrame([dict(condition="frequent_relocation", architecture="independent", variant=v,
                       n=30, successes=s) for v, s in [("nearest", 12), ("mixture", 13)]]).to_csv(
                           source / "evaluation_summary.csv", index=False)
    pd.DataFrame([dict(condition="frequent_relocation", architecture="independent", variant="mixture",
                       metric=metric, difference=value, low=-0.135481, high=0.194587,
                       improvements=1, harms=0) for metric, value in
                  [("success_by_deadline", 1/30), ("completion_cost", -1.8)]]).to_csv(
                      source / "paired_differences.csv", index=False)
    (source / "protocol.json").write_text(json.dumps(dict(protocol_version=2, confidence_threshold=0.9)))
    for name in ["policy_activity", "changed_choice_example", "endpoint_coverage"]:
        (source / "figures" / f"{name}.png").write_bytes(name.encode())
    export_paper_results(source, destination)
    saved = pd.read_csv(destination / "dispatch_summary.csv").set_index("variant")
    assert saved.loc["nearest", "successes"] == 12 and saved.loc["mixture", "successes"] == 13
    assert pd.isna(saved.loc["nearest", "paired_success_difference"])
    assert saved.loc["mixture", "paired_success_difference"] == pytest.approx(1/30)
    assert saved.loc["mixture", "paired_success_low"] == -0.135481
    assert saved.protocol_version.eq(2).all() and saved.confidence_threshold.eq(0.9).all()
    assert len(list((destination / "figures").glob("*.png"))) == 2
    assert (destination / "figures" / "dispatch_policy_activity.png").read_bytes() == b"policy_activity"


def test_passive_coverage_refresh_does_not_change_query_inputs_or_random_state():
    from sim.harness import SimConfig, Simulation
    cfg = SimConfig(n_robots=2, use_line_of_sight=True, query_times=[2], time_limit=3)
    full, sparse = Simulation(cfg, seed=100), Simulation(cfg.with_overrides(exploration_observe_interval=1e9), seed=100)
    for sim in [full, sparse]:
        sim.run(time_limit=2)
    for a, b in zip(full.robots, sparse.robots):
        np.testing.assert_array_equal(a.position, b.position)
        assert full.robot_rngs[a.id].bit_generator.state == sparse.robot_rngs[b.id].bit_generator.state
        for target in a.beliefs:
            if a.beliefs[target].valid:
                np.testing.assert_array_equal(a.beliefs[target].mean, b.beliefs[target].mean)
                np.testing.assert_array_equal(a.beliefs[target].cov, b.beliefs[target].cov)
            else:
                assert not b.beliefs[target].valid


def test_intervals_do_not_claim_certainty_without_discordance():
    difference, low, high, improved, harmed = paired_binary_interval(np.ones(30), np.ones(30))
    assert difference == improved == harmed == 0
    assert low < 0 < high
    low, high = wilson(30, 30)
    assert 0 < low < 1 and high == pytest.approx(1)


def test_paired_difference_direction_and_bootstrap_are_reproducible():
    difference, low, high, improved, harmed = paired_binary_interval([1]*30, [0]*30)
    assert difference == 1 and improved == 30 and harmed == 0
    assert 0 < low <= high <= 1
    assert bootstrap_mean([1, -1, 3]) == bootstrap_mean([1, -1, 3])
    assert bootstrap_mean([0]*30) == (0, 0, 0)
    with pytest.raises(ValueError):
        bootstrap_mean([np.nan])


def test_complete_mini_study_resumes_and_recreates_analysis(tmp_path):
    from sim.harness import SimConfig
    base = SimConfig(n_robots=2, sensor_range=30, patrol=False, robot_avoidance=False,
                     target_motion="teleport", relocation_dist="none", query_times=[0.2],
                     dispatch_replan_on_belief_change=False, dispatch_timeout=0.3, time_limit=1)
    # Use the full protocol contract, with tiny simulator horizons for integration.
    protocol = json.loads(Path("sim/configs/dispatch_study.json").read_text())
    base_path = tmp_path / "base.json"
    base_path.write_text(json.dumps(base.to_dict()))
    protocol.update(base_config=str(base_path), splits={"development": {"first_seed": 10, "n_seeds": 1},
                    "evaluation": {"first_seed": 100, "n_seeds": 2}},
                    conditions={"default": {}}, strategies=["independent"], bootstrap_repetitions=100)
    protocol_path = tmp_path / "protocol.json"
    protocol_path.write_text(json.dumps(protocol))
    output = tmp_path / "study"
    command = [sys.executable, "-B", "scripts/run_dispatch_experiments.py", "--protocol", str(protocol_path),
               "--out", str(output), "--workers", "1"]
    subprocess.run(command, check=True, capture_output=True, text=True)
    original = (output / "queries.csv").read_bytes()
    subprocess.run(command, check=True, capture_output=True, text=True)
    assert (output / "queries.csv").read_bytes() == original
    assert (output / "source.zip").exists()
    from sim.dispatch_analysis import analyse_study
    summary, paired = analyse_study(output)
    assert len(summary) == 3 and summary.n.eq(2).all()
    assert len(paired) == 6
    assert set(pd.read_csv(output / "analysis_trials.csv").split) == {"development", "evaluation"}
    assert paired[paired.metric == "success_by_deadline"].low.lt(0).all()
    # The archived-source check should reject a changed protocol at the same destination.
    protocol["confidence_threshold"] = 0.5
    protocol_path.write_text(json.dumps(protocol))
    assert subprocess.run(command, capture_output=True).returncode != 0
