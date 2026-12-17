"""Who answers a query depends on how the team is organised.

``global`` (the original behaviour) lets the dispatcher read every robot's
belief instantly: an upper bound that no real team could reach without a
coordinator that never fails and links that never drop.  The two modes here
pay for the organisation they model:

* ``hungarian`` (centralized): the server holds the fused beliefs.  All queries
  due at the same time are assigned together by solving the optimal assignment
  (Hungarian algorithm) of available robots to targets on planned route length
  to the *server's* belief.  If the server is down nothing is dispatched.
* ``central_greedy``: the same server, but queries are served one by one in order,
  each getting the nearest free robot.
* ``auction`` (decentralized): a query reaches one entry robot, which floods a
  request over the communication graph (at most ``hop_limit`` hops); every
  available robot that the request and its reply reach, each hop losing the
  message with ``packet_loss_prob``, bids the planned route length to its *own*
  belief; the entry robot awards the target to the lowest bid (ties: lower id).
  Targets are auctioned one after another, a winner not bidding again.

Both use the nearest-route cost and the route-eligibility rules of
``sim/dispatch.py``; neither reads the true target position.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
from scipy.optimize import linear_sum_assignment

from .dispatch import evaluate_dispatch_route
from .planning import path_length
from .robot import Belief, Robot

MODES = ("global", "strategy", "hungarian", "central_greedy", "auction", "search")
Assignment = Tuple[Optional[int], Optional[Belief], str, int]    # robot id, belief to drive to, reason, bidders


def resolve_mode(mode: str, strategy_name: str) -> str:
    """``strategy`` picks the organisation that matches the tracking strategy."""
    if mode not in MODES:
        raise ValueError(f"unknown dispatch_mode {mode!r}; expected one of {MODES}")
    if mode != "strategy":
        return mode
    return {"centralized": "hungarian", "centralized_clear": "hungarian",
            "decentralized": "search"}.get(strategy_name, "global")


def _cost(robot: Robot, belief: Optional[Belief], env) -> Optional[float]:
    status, path = evaluate_dispatch_route(robot, belief, env)
    return path_length([robot.position] + path) if status == "eligible" else None


def hungarian_allocate(targets, robots: List[Robot], busy: set, hub: Dict[int, Belief],
                       coordinator_up: bool, env, greedy: bool = False) -> Dict[int, Assignment]:
    """Optimal assignment of available robots to the queried targets, or with
    ``greedy`` the server takes the queries in order and gives each the nearest
    robot still free (the same server, belief and cost, without the joint optimum)."""
    if not coordinator_up:
        return {t.id: (None, None, "coordinator_down", 0) for t in targets}
    free = [r for r in robots if not r.failed and r.id not in busy]
    out: Dict[int, Assignment] = {t.id: (None, None, "no_robot_available", 0) for t in targets}
    if not free or not targets:
        return out
    costs = [[_cost(r, hub.get(t.id), env) for t in targets] for r in free]
    finite = [c for row in costs for c in row if c is not None]
    if not finite:
        return out
    if greedy:
        taken = set()
        for j, tg in enumerate(targets):
            pick = min(((row[j], free[i].id, i) for i, row in enumerate(costs)
                        if row[j] is not None and free[i].id not in taken), default=None)
            if pick is not None:
                taken.add(pick[1])
                out[tg.id] = (pick[1], hub[tg.id], "central_greedy", len(free))
        return out
    big = 10.0 * (max(finite) + 1.0)                       # an infeasible pair is chosen only if forced
    matrix = np.array([[big if c is None else c for c in row] for row in costs])
    for i, j in zip(*linear_sum_assignment(matrix)):
        if costs[i][j] is not None:
            out[targets[j].id] = (free[i].id, hub[targets[j].id], "hungarian", len(free))
    return out


def _reach(graph, entry: int, hop_limit: Optional[int]) -> Dict[int, int]:
    """Hops from ``entry`` to every robot the flood can reach."""
    hops, frontier = {entry: 0}, [entry]
    while frontier and (hop_limit is None or hops[frontier[0]] < hop_limit):
        nxt = []
        for u in frontier:
            for v in graph.neighbors(u):
                if v not in hops:
                    hops[v] = hops[u] + 1
                    nxt.append(v)
        frontier = nxt
    return hops


def auction_allocate(targets, robots: List[Robot], busy: set, graph, loss: float,
                     hop_limit: Optional[int], rng: np.random.Generator, env) -> Dict[int, Assignment]:
    """Sequential flooded auction; every robot bids on its own belief."""
    alive = [r for r in robots if not r.failed]
    by_id = {r.id: r for r in alive}
    taken = set(busy)
    out: Dict[int, Assignment] = {}
    for tg in targets:
        if not alive:
            out[tg.id] = (None, None, "no_robot_available", 0)
            continue
        entry = alive[int(rng.integers(len(alive)))].id
        hops = _reach(graph, entry, hop_limit) if entry in graph else {entry: 0}
        bids = []
        for rid, h in hops.items():
            if rid in taken or (loss > 0 and rng.random() < 1.0 - (1.0 - loss) ** (2 * h)):
                continue                                    # busy, or the request or the reply was lost
            c = _cost(by_id[rid], by_id[rid].beliefs.get(tg.id), env)
            if c is not None:
                bids.append((c, rid))
        if not bids:
            out[tg.id] = (None, None, "no_robot_available", len(hops))
            continue
        _, rid = min(bids)
        taken.add(rid)
        out[tg.id] = (rid, by_id[rid].beliefs[tg.id], "auction", len(bids))
    return out
