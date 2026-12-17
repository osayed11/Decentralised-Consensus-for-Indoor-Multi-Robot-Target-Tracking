"""Mathematical and integration tests of confidence-constrained dispatch."""
from types import SimpleNamespace

import numpy as np
import pytest

from sim.dispatch import select_robot_for_dispatch
from sim.dispatch_selection import DispatchSelectionPolicy, endpoint_confidence
from sim.environment import Environment
from sim.harness import SimConfig, Simulation
from sim.robot import Belief, Robot


def confidence(cov, **kwargs):
    return endpoint_confidence([0, 0], cov, kwargs.pop("endpoint", [0, 0]),
                               kwargs.pop("success_radius", 1),
                               kwargs.pop("arrival_tolerance", 0), **kwargs)


def test_isotropic_bound_equals_exact_disk_probability():
    assert confidence(np.eye(2) * 0.25) == pytest.approx(1 - np.exp(-2))
    assert confidence(np.eye(2) * 0.25, p_stay=0.4) == pytest.approx(0.4 * (1 - np.exp(-2)))


def test_tolerance_and_goal_adjustment_reduce_available_capture_radius():
    q = confidence(np.eye(2) * 0.25, endpoint=[0.3, 0], arrival_tolerance=0.2)
    assert q == pytest.approx(1 - np.exp(-0.5))
    assert confidence(np.eye(2), endpoint=[2, 0]) == 0
    assert confidence(np.eye(2), arrival_tolerance=1) == 0


def test_anisotropic_bound_is_rotation_invariant_and_conservative():
    covariance = np.diag([0.01, 0.25])
    rotation = np.array([[0.6, -0.8], [0.8, 0.6]])
    expected = 1 - np.exp(-2)
    assert confidence(covariance) == pytest.approx(expected)
    assert confidence(rotation @ covariance @ rotation.T) == pytest.approx(expected)
    samples = np.random.default_rng(83).normal(size=(100000, 2)) * [0.1, 0.5]
    assert (np.linalg.norm(samples, axis=1) <= 1).mean() >= expected - 0.005


def test_confidence_decreases_with_variance_and_increases_with_capture_radius():
    assert confidence(np.eye(2) * 0.1) > confidence(np.eye(2))
    assert confidence(np.eye(2), success_radius=2) > confidence(np.eye(2))
    assert confidence(np.eye(2), arrival_tolerance=0.2) < confidence(np.eye(2))


@pytest.mark.parametrize("cov", [None, [[1]], [[1, 2], [0, 1]],
                                  [[-1, 0], [0, 1]], [[np.inf, 0], [0, 1]], "invalid"])
def test_invalid_uncertainty_is_unknown(cov):
    assert np.isnan(confidence(cov))


@pytest.mark.parametrize("stay", [-0.1, 1.1, np.nan, np.inf, None])
def test_invalid_mixture_weight_is_unknown(stay):
    assert np.isnan(confidence(np.eye(2), p_stay=stay))


def test_zero_and_rank_one_covariances_are_handled_without_inverse():
    assert confidence(np.zeros((2, 2)), p_stay=0.7) == 0.7
    assert confidence(np.zeros((2, 2)), endpoint=[2, 0]) == 0
    assert 0 < confidence(np.diag([0, 1])) < 1


def scene():
    env = Environment.from_size(12, 12)
    robots = [Robot(7, np.array([2., 2.])), Robot(42, np.array([8., 2.]))]
    robots[0].beliefs[3] = Belief(np.array([3., 2.]), np.eye(2))
    robots[1].beliefs[3] = Belief(np.array([8., 5.]), np.eye(2) * 0.01)
    return env, robots, {r.id: r.beliefs for r in robots}, SimpleNamespace(id=3)


def test_more_distant_confident_robot_is_selected_and_baseline_remains_nearest():
    env, robots, beliefs, target = scene()
    policy = DispatchSelectionPolicy("confidence_constrained")
    assert policy(robots, beliefs, target, env) == 42
    decision = policy.last_decision
    assert decision.reason == "shortest_confident_route" and not decision.fallback
    assert decision.confidence >= 0.9
    assert select_robot_for_dispatch(robots, beliefs, target, env) == 7
    assert DispatchSelectionPolicy()(robots, beliefs, target, env) == 7


def test_nearest_qualifying_route_and_ties_use_distance_then_id():
    env, robots, beliefs, target = scene()
    robots[0].beliefs[3].cov = np.eye(2) * 0.01
    policy = DispatchSelectionPolicy("confidence_constrained")
    assert policy(robots, beliefs, target, env) == 7
    robots[0].beliefs[3].mean = np.array([5., 2.])  # both lengths exactly 3
    assert policy(list(reversed(robots)), beliefs, target, env) == 7


def test_low_confidence_falls_back_to_nearest_and_is_explicit():
    env, robots, beliefs, target = scene()
    robots[1].beliefs[3].cov = np.eye(2)
    policy = DispatchSelectionPolicy("confidence_constrained")
    assert policy(robots, beliefs, target, env) == 7
    assert policy.last_decision.fallback
    assert policy.last_decision.reason == "confidence_unmet_nearest_fallback"
    assert not any(c.meets_confidence for c in policy.last_decision.candidates)


def test_unknown_covariance_never_counts_as_confident_but_keeps_fallback_eligibility():
    env, robots, beliefs, target = scene()
    robots[0].beliefs[3].cov = None
    policy = DispatchSelectionPolicy("confidence_constrained")
    assert policy(robots, beliefs, target, env) == 42
    assert policy.last_decision.candidates[0].confidence_status == "unknown"
    robots[1].beliefs[3].cov = None
    assert policy(robots, beliefs, target, env) == 7
    assert policy.last_decision.fallback and np.isnan(policy.last_decision.confidence)


def test_p_stay_can_prevent_a_confident_stale_belief_from_qualifying():
    env, robots, beliefs, target = scene()
    robots[0].beliefs[3].cov = np.eye(2) * 0.01
    robots[0].beliefs[3].p_stay = 0.1
    assert DispatchSelectionPolicy("confidence_constrained")(robots, beliefs, target, env) == 42
    assert DispatchSelectionPolicy("confidence_constrained", use_p_stay=False)(robots, beliefs, target, env) == 7


def test_no_candidate_is_distinct_from_confidence_fallback():
    env, robots, beliefs, target = scene()
    robots[0].fail(0)
    robots[1].beliefs.clear()
    policy = DispatchSelectionPolicy("confidence_constrained")
    assert policy(robots, beliefs, target, env) is None
    assert policy.last_decision.reason == "no_eligible_candidate"
    assert not policy.last_decision.fallback
    assert policy([], {}, target, env) is None


def test_policy_skips_unreachable_routes_even_with_perfect_confidence():
    grid = np.zeros((24, 24), dtype=bool)
    grid[:, 12] = True
    env = Environment(grid=grid, resolution=0.5, robot_radius=0)
    robots = [Robot(7, np.array([5.25, 2.25])), Robot(42, np.array([3.25, 2.25]))]
    robots[0].beliefs[3] = Belief(np.array([6.75, 2.25]), np.zeros((2, 2)))
    robots[1].beliefs[3] = Belief(np.array([3.25, 6.25]), np.eye(2) * 0.01)
    policy = DispatchSelectionPolicy("confidence_constrained")
    assert policy(robots, {r.id: r.beliefs for r in robots}, SimpleNamespace(id=3), env) == 42
    assert policy.last_decision.candidates[0].eligibility == "no_path"


def test_confidence_fallback_is_preserved_in_query_and_candidate_records():
    from sim.dispatch_experiments import RecordedDispatchSelector, dispatch_outcomes
    sim = Simulation(SimConfig(dispatch_policy="confidence_constrained", patrol=False))
    for robot in sim.robots:
        robot.beliefs[0] = Belief(robot.position.copy(), np.eye(2) * 0.01, p_stay=0.1)
    records = []
    sim.dispatcher.selector = RecordedDispatchSelector(sim, records)
    result = sim.dispatcher.query_target(sim.targets[0], sim.robots, 0)
    assert result.launched and result.policy == "confidence_constrained"
    assert result.confidence_fallback and result.confidence_at_dispatch <= 0.1
    assert result.selection_reason == "confidence_unmet_nearest_fallback"
    assert all(row["confidence_fallback"] and not row["meets_confidence"] for row in records)
    assert sum(row["selected"] for row in records) == 1
    assert dispatch_outcomes(sim).iloc[0].confidence_fallback


def test_snapped_goal_shift_enters_confidence_bound():
    env = Environment.from_size(12, 12, resolution=0.5, robot_radius=0)
    robot = Robot(7, np.array([2., 2.]))
    belief = Belief(np.array([0.25, 2.25]), np.eye(2) * 0.01)  # boundary obstacle
    policy = DispatchSelectionPolicy("confidence_constrained", success_radius=0.2)
    score = policy.score_candidate(robot, belief, env)
    assert score.eligibility == "eligible"
    assert np.linalg.norm(np.asarray(score.endpoint) - belief.mean) > 0.2
    assert score.confidence == 0 and not score.meets_confidence


@pytest.mark.parametrize("override", [
    {"dispatch_policy": "oracle"}, {"dispatch_confidence_threshold": -0.1},
    {"dispatch_confidence_threshold": 1.1}, {"dispatch_confidence_threshold": np.nan},
    {"dispatch_success_radius": 0}, {"dispatch_use_p_stay": "false"},
])
def test_bad_policy_configuration_is_rejected(override):
    with pytest.raises(ValueError):
        SimConfig.from_dict(override)


@pytest.mark.parametrize("strategy", ["independent", "centralized", "decentralized"])
def test_simulator_uses_policy_and_records_decision_with_every_strategy(strategy):
    cfg = SimConfig(strategy=strategy, dispatch_mode="global", dispatch_policy="confidence_constrained",
                    n_robots=2, sensor_range=30, patrol=False, robot_avoidance=False,
                    relocation_dist="none", query_times=[0.2], time_limit=1,
                    dispatch_replan_on_belief_change=False)
    sim = Simulation(cfg, seed=5)
    sim.run()
    result, = sim.dispatcher.results
    assert result.launched and result.policy == "confidence_constrained"
    assert result.selection_reason == "shortest_confident_route"
    assert not result.confidence_fallback and result.confidence_at_dispatch >= 0.9
    assert result.confidence_threshold == 0.9
