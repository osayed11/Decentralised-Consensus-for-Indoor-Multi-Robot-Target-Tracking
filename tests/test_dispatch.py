"""Belief-only nearest-route dispatch baseline and pipeline integration."""
from types import SimpleNamespace

import numpy as np
import pytest

from sim.dispatch import Dispatcher, select_robot_for_dispatch
from sim.environment import Environment
from sim.harness import SimConfig, Simulation
from sim.planning import path_length, plan_path
from sim.robot import Belief, Robot
from sim.target import Target


TARGET_ID = 7


def robot_with_belief(robot_id, position, mean):
    robot = Robot(robot_id, np.array(position, dtype=float))
    robot.beliefs[TARGET_ID] = Belief(mean=mean)
    return robot


def select(robots, env):
    # Deliberately provide no target position: selection needs only its ID.
    return select_robot_for_dispatch(
        robots, {r.id: r.beliefs for r in robots}, SimpleNamespace(id=TARGET_ID), env)


def test_uses_supplied_beliefs_and_requested_target_id():
    env = Environment.from_size(12, 12)
    robots = [robot_with_belief(7, [2, 2], np.array([2., 2.])),
              robot_with_belief(42, [8, 2], np.array([2., 2.]))]
    beliefs = {7: {TARGET_ID: Belief(np.array([9., 9.])),
                   0: Belief(np.array([2., 2.]))},
               42: {TARGET_ID: Belief(np.array([8., 3.])),
                    0: Belief(np.array([2., 2.]))}}
    assert select_robot_for_dispatch(
        robots, beliefs, SimpleNamespace(id=TARGET_ID), env) == 42


def test_route_distance_can_favour_the_euclidean_farther_robot():
    grid = np.zeros((24, 24), dtype=bool)
    grid[:18, 12] = True  # detour around the top of a vertical wall
    env = Environment(grid=grid, resolution=0.5, robot_radius=0)
    robots = [robot_with_belief(7, [5.25, 2.25], np.array([6.75, 2.25])),
              robot_with_belief(42, [3.25, 2.25], np.array([3.25, 6.25]))]
    near, far = robots
    assert np.linalg.norm(near.position - near.beliefs[TARGET_ID].mean) < 4
    assert path_length([near.position] + plan_path(
        near.position, near.beliefs[TARGET_ID].mean, env)) > 4
    assert select(robots, env) == far.id


def test_failed_robot_is_not_a_candidate():
    env = Environment.from_size(12, 12)
    robots = [robot_with_belief(7, [2, 2], np.array([2., 2.])),
              robot_with_belief(42, [8, 2], np.array([8., 3.]))]
    robots[0].fail(0)
    assert select(robots, env) == 42


@pytest.mark.parametrize("mean", [
    None, np.array([np.nan, 2]), np.array([np.inf, 2]),
    np.array([2, -np.inf]), [2], [2, 3, 4], [[2, 3]], "invalid",
    np.array([-1., 2.]), np.array([12., 2.]),
])
def test_unusable_estimate_does_not_hide_an_available_candidate(mean):
    env = Environment.from_size(12, 12)
    robots = [robot_with_belief(7, [2, 2], mean),
              robot_with_belief(42, [8, 2], np.array([8., 3.]))]
    assert select(robots, env) == 42


def test_missing_robot_or_target_belief_is_skipped():
    env = Environment.from_size(12, 12)
    robots = [Robot(7, np.array([2., 2.])), Robot(42, np.array([8., 2.]))]
    beliefs = {7: {0: Belief(np.array([2., 2.]))},
               42: {TARGET_ID: Belief(np.array([8., 3.]))}}
    assert select_robot_for_dispatch(
        robots, beliefs, SimpleNamespace(id=TARGET_ID), env) == 42
    del beliefs[42]
    assert select_robot_for_dispatch(
        robots, beliefs, SimpleNamespace(id=TARGET_ID), env) is None


def test_unreachable_estimate_is_skipped_and_none_returned_without_alternatives():
    grid = np.zeros((24, 24), dtype=bool)
    grid[:, 12] = True  # two disconnected rooms
    env = Environment(grid=grid, resolution=0.5, robot_radius=0)
    robots = [robot_with_belief(7, [5.25, 2.25], np.array([6.75, 2.25])),
              robot_with_belief(42, [3.25, 2.25], np.array([3.25, 6.25]))]
    assert plan_path(robots[0].position, robots[0].beliefs[TARGET_ID].mean, env) == []
    assert select(robots, env) == 42
    assert select(robots[:1], env) is None


@pytest.mark.parametrize("reverse", [False, True])
def test_equal_route_lengths_use_robot_id_independently_of_input_order(reverse):
    env = Environment.from_size(12, 12)
    robots = [robot_with_belief(7, [2, 2], np.array([4., 2.])),
              robot_with_belief(42, [8, 2], np.array([10., 2.]))]
    if reverse:
        robots.reverse()
    assert select(robots, env) == 7


def test_robot_already_at_its_estimate_has_zero_route_cost():
    env = Environment.from_size(12, 12)
    robots = [robot_with_belief(7, [2, 2], np.array([2., 2.])),
              robot_with_belief(42, [8, 2], np.array([8., 3.]))]
    target = Target(TARGET_ID, np.array([2., 2.]), interval_dist="none")
    dispatcher = Dispatcher(env)
    result = dispatcher.query_target(target, robots, 0)
    assert result.robot_id == 7
    assert result.planned_path_length == 0
    assert dispatcher.step(0, robots) == [result]
    assert result.success is True and not target.paused


def test_empty_route_is_accepted_only_when_already_within_arrival_tolerance(monkeypatch):
    env = Environment.from_size(12, 12)
    robots = [robot_with_belief(7, [2, 2], np.array([2.05, 2.])),
              robot_with_belief(42, [8, 2], np.array([8., 3.]))]
    monkeypatch.setattr("sim.dispatch.plan_path", lambda *args: [])
    assert select(robots, env) == 7
    robots[0].beliefs[TARGET_ID].mean = np.array([3., 2.])
    assert select(robots, env) is None


def test_blocked_goal_uses_the_existing_planners_snapped_route():
    grid = np.zeros((24, 24), dtype=bool)
    grid[:, 12] = True
    env = Environment(grid=grid, resolution=0.5, robot_radius=0)
    robots = [robot_with_belief(7, [4.25, 2.25], np.array([6.25, 2.25])),
              robot_with_belief(42, [2.25, 8.25], np.array([2.25, 11.25]))]
    path = plan_path(robots[0].position, robots[0].beliefs[TARGET_ID].mean, env)
    assert path and env.is_free(path[-1])
    assert not np.allclose(path[-1], robots[0].beliefs[TARGET_ID].mean)
    dispatcher = Dispatcher(env)
    result = dispatcher.query_target(Target(TARGET_ID, np.array([9., 9.])), robots, 0)
    assert result.robot_id == 7
    assert result.planned_path_length == pytest.approx(path_length([robots[0].position] + path))
    np.testing.assert_allclose(robots[0].path[-1], path[-1])


def test_selection_does_not_mutate_robot_state_or_beliefs():
    env = Environment.from_size(12, 12)
    robot = robot_with_belief(7, [2, 2], np.array([4., 2.]))
    robot.beliefs[TARGET_ID].cov = np.eye(2)
    robot.set_path([np.array([2., 8.])])
    assert select([robot], env) == 7
    np.testing.assert_array_equal(robot.position, [2, 2])
    np.testing.assert_array_equal(robot.path, [[2, 8]])
    np.testing.assert_array_equal(robot.beliefs[TARGET_ID].mean, [4, 2])
    np.testing.assert_array_equal(robot.beliefs[TARGET_ID].cov, np.eye(2))
    assert robot.mode == "patrol" and robot.distance_travelled == 0


def test_empty_team_returns_none():
    assert select([], Environment.from_size(12, 12)) is None


def test_dispatcher_sends_available_robot_and_records_actual_success():
    env = Environment.from_size(12, 12)
    robots = [robot_with_belief(7, [2, 2], np.array([5., 2.])),
              robot_with_belief(42, [9, 9], np.array([2., 9.]))]
    target = Target(TARGET_ID, np.array([5., 2.]), interval_dist="none")
    dispatcher = Dispatcher(env)
    result = dispatcher.query_target(target, robots, 0)
    assert result.robot_id == 7 and target.paused
    assert result.planned_path_length == pytest.approx(3)
    for step in range(101):
        dispatcher.step(step * 0.1, robots)
        if result.success is not None:
            break
        robots[0].step(0.1, env)
    assert result.success is True and result.reason == "reached_target"
    assert 0 < result.duration < 10
    assert result.distance_travelled == pytest.approx(robots[0].distance_travelled)
    assert not target.paused and not dispatcher.active


@pytest.mark.parametrize("strategy", ["independent", "centralized", "decentralized"])
def test_simulation_queries_run_with_each_coordination_strategy(strategy):
    cfg = SimConfig(strategy=strategy, dispatch_mode="global", n_robots=2, sensor_range=30,
                    patrol=False, robot_avoidance=False, relocation_dist="none",
                    query_times=[0.2], time_limit=1)
    sim = Simulation(cfg, seed=5)
    sim.run()
    result, = sim.dispatcher.results
    assert result.robot_id in {r.id for r in sim.robots}
    assert np.isfinite(result.planned_path_length)
    assert result.reason not in ("no_robot_available", "no_belief", "no_path")
