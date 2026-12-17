"""Query / dispatch mechanism.

Infrastructure (complete): ``Dispatcher`` -- pauses relocation, plans a path
to the chosen robot's belief, drives it there, judges success/failure, logs.

The baseline selects the shortest feasible route to a robot's own estimate.
Configurable confidence-constrained selection is in dispatch_selection.py.
Ground truth is used only by the execution/scoring pipeline.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

import numpy as np

from .environment import Environment
from .planning import plan_path, path_length
from .robot import Belief, Robot
from .target import Target


def select_robot_for_dispatch(robots: List[Robot], beliefs: Dict[int, Dict[int, Belief]],
                              target: Target, env: Environment) -> Optional[int]:
    """Choose the shortest route to a robot's own queried target estimate.

    ``beliefs[robot_id][target_id]`` supplies the estimate; only ``target.id``
    is read. The dispatcher supplies available robots (excluding busy ones).
    Failed robots, unusable estimates and infeasible routes are skipped.
    Covariance is deliberately unused by this nearest-route baseline.

    Routes use the same planner as dispatch execution, including its snapping
    of obstructed goals to nearby free space. Out-of-map estimates are rejected
    before the planner can clip their coordinates. Empty routes count as zero
    distance only when already within the robot's arrival tolerance, matching
    ``Dispatcher.query_target``. Exact distance ties use the smaller robot ID.
    Returns None if no candidate qualifies, without changing robot state.
    """
    best = None  # (planned route length, robot ID)
    for robot in robots:
        status, path = evaluate_dispatch_route(robot, beliefs.get(robot.id, {}).get(target.id), env)
        if status != "eligible":
            continue
        key = (path_length([robot.position] + path), robot.id)
        if best is None or key < best:
            best = key
    return best[1] if best is not None else None


def evaluate_dispatch_route(robot: Robot, belief: Optional[Belief],
                            env: Environment):
    """Return (eligibility reason, route) for selection and query diagnostics.

    No target truth, covariance, random draws or robot-state changes are used.
    An empty eligible route represents arrival within waypoint tolerance.
    """
    if robot.failed:
        return "robot_failed", []
    if belief is None or not belief.valid:
        return "no_belief", []
    try:
        goal = np.array(belief.mean, dtype=float, copy=True)
        position = np.asarray(robot.position, dtype=float)
    except (TypeError, ValueError):
        return "invalid_position", []
    if goal.shape != (2,) or position.shape != (2,):
        return "invalid_position", []
    if not np.all(np.isfinite(goal)) or not np.all(np.isfinite(position)):
        return "invalid_position", []
    if not env.in_bounds(goal) or not env.in_bounds(position):
        return "out_of_map", []
    path = plan_path(position, goal, env)
    if not path and np.linalg.norm(position - goal) > robot.waypoint_tol:
        return "no_path", []
    return "eligible", path


def _brake(robot: Robot, stop_dist: float = 0.35) -> None:
    """Replace the robot's path with a short stop point along its current
    segment so it decelerates smoothly instead of halting instantly."""
    if robot.failed or not robot.path:
        robot.path = []
        return
    wp = robot.path[0]
    seg = wp - robot.position
    d = float(np.linalg.norm(seg))
    robot.path = [wp] if d <= stop_dist else [robot.position + seg / d * stop_dist]


@dataclass
class DispatchResult:
    query_id: int
    target_id: int
    robot_id: Optional[int]
    t_start: float
    t_end: float = np.nan
    success: Optional[bool] = None
    reason: str = ""
    belief_error_at_dispatch: float = np.nan
    planned_path_length: float = np.nan
    distance_travelled: float = np.nan
    launched: bool = False
    policy: str = "nearest_route"
    selection_reason: str = ""
    confidence_at_dispatch: float = np.nan
    confidence_threshold: float = np.nan
    confidence_fallback: bool = False
    n_bidders: int = 0
    final_robot_x: float = np.nan
    final_robot_y: float = np.nan

    @property
    def duration(self) -> float:
        return self.t_end - self.t_start


@dataclass
class ActiveDispatch:
    result: DispatchResult
    robot: Robot
    target: Target
    start_distance: float
    goal: np.ndarray


@dataclass
class Dispatcher:
    env: Environment
    success_radius: float = 1.0      # robot within this of TRUE target => success
    timeout: float = 120.0           # seconds per dispatch
    replan_on_belief_change: bool = True
    selector: Callable = select_robot_for_dispatch
    results: List[DispatchResult] = field(default_factory=list)
    active: Dict[int, ActiveDispatch] = field(default_factory=dict)  # target_id -> dispatch
    _next_query_id: int = 0

    def query_target(self, target: Target, robots: List[Robot], t: float,
                     assigned=None) -> DispatchResult:
        """Simulates "user asks where the item is"."""
        qid = self._next_query_id
        self._next_query_id += 1
        res = DispatchResult(query_id=qid, target_id=target.id, robot_id=None, t_start=t)
        if target.id in self.active:
            res.t_end, res.success, res.reason = t, False, "already_dispatching"
            self.results.append(res)
            return res
        if assigned is not None:           # allocated by the team's own protocol (sim/dispatch_allocation.py)
            rid, assigned_belief, why, res.n_bidders = assigned
            res.policy = res.selection_reason = why
        else:
            assigned_belief = None
            beliefs = {r.id: r.beliefs for r in robots}
            busy = {ad.robot.id for ad in self.active.values()}
            available = [r for r in robots if not r.failed and r.id not in busy]
            rid = self.selector(available, beliefs, target, self.env)
            decision = getattr(self.selector, "last_decision", None)
            if decision is not None:
                res.policy, res.selection_reason = decision.policy, decision.reason
                res.confidence_at_dispatch = decision.confidence
                res.confidence_threshold = decision.threshold
                res.confidence_fallback = decision.fallback
        if rid is None:
            res.t_end, res.success = t, False
            res.reason = res.selection_reason if assigned is not None and why == "coordinator_down" else "no_robot_available"
            self.results.append(res)
            return res
        robot = next(r for r in robots if r.id == rid)
        belief = assigned_belief if assigned_belief is not None else robot.beliefs.get(target.id, Belief())
        if not belief.valid:
            res.robot_id = rid
            res.t_end, res.success, res.reason = t, False, "no_belief"
            self.results.append(res)
            return res

        target.pause_relocation()
        goal = np.array(belief.mean, dtype=float, copy=True)
        path = plan_path(robot.position, goal, self.env)
        res.robot_id = rid
        res.belief_error_at_dispatch = float(np.linalg.norm(goal - target.position))
        if not path and np.linalg.norm(robot.position - goal) > robot.waypoint_tol:
            target.resume_relocation()
            res.t_end, res.success, res.reason = t, False, "no_path"
            self.results.append(res)
            return res
        res.planned_path_length = path_length([robot.position] + path)
        robot.set_path(path)
        res.launched = True
        robot.mode = "dispatch"
        self.active[target.id] = ActiveDispatch(res, robot, target, robot.distance_travelled, goal)
        self.results.append(res)
        return res

    def step(self, t: float, robots: List[Robot]) -> List[DispatchResult]:
        """Advance active dispatches; returns the ones finished this step."""
        finished = []
        for tid, ad in list(self.active.items()):
            r, tg, res = ad.robot, ad.target, ad.result
            dist_true = float(np.linalg.norm(r.position - tg.position))
            if r.failed:
                self._finish(ad, t, False, "robot_failed")
            elif dist_true <= self.success_radius:
                self._finish(ad, t, True, "reached_target")
            elif t - res.t_start > self.timeout:
                self._finish(ad, t, False, "timeout")
            elif not r.has_path:
                # Arrived at the belief position. Re-plan if the belief moved
                # (e.g. the strategy updated it en route), else fail.
                b = r.beliefs.get(tid, Belief())
                if self.replan_on_belief_change and b.valid and np.linalg.norm(b.mean - ad.goal) > r.waypoint_tol:
                    ad.goal = np.asarray(b.mean, dtype=float)
                    r.set_path(plan_path(r.position, ad.goal, self.env))
                    if not r.has_path:
                        self._finish(ad, t, False, "no_path_on_replan")
                else:
                    self._finish(ad, t, False, "target_not_at_belief")
            else:
                continue
            if res.success is not None:
                finished.append(res)
        return finished

    def _finish(self, ad: ActiveDispatch, t: float, success: bool, reason: str) -> None:
        res = ad.result
        res.t_end, res.success, res.reason = t, success, reason
        res.final_robot_x, res.final_robot_y = map(float, ad.robot.position)
        res.distance_travelled = ad.robot.distance_travelled - ad.start_distance
        ad.robot.mode = "patrol" if not ad.robot.failed else "idle"
        _brake(ad.robot)
        ad.target.resume_relocation()
        del self.active[ad.target.id]
