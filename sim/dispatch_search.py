"""Query-time cooperative search: decentralised dispatch that does not give up.

Ordinary dispatch drives one robot to its belief and fails if the target is
not there.  In our runs that is the main failure: the target was moved unseen
and the belief is metres off.  But during a dispatch the target is held still,
so it is *somewhere*, and the team can find it.  Here a query becomes a team
search that runs entirely on robot-to-robot messages:

1. **Cleared map (a CRDT).**  Every robot keeps, per target, the last time it
   saw each cell of a coarse grid empty.  Maps are merged by element-wise max,
   which is commutative, associative and idempotent, so copies converge
   whatever the order, duplication or loss of messages, without consensus
   rounds.  Maps are exchanged only while a search is active.
2. **Search belief from the tracker.**  Where to look combines the consensus
   belief and its probability of not having moved (``p_stay``): a Gaussian
   (weight ``p_stay``) minus cells seen empty since the last sighting, plus an
   "elsewhere" part (weight ``1 - p_stay``) spread over the free space, each
   cell discounted by how recently it was seen empty (a cell checked at time
   tau can hold the target only if it was brought there since, probability
   ``1 - exp(-(t_query - tau) / mean_rest)``).  A cell seen empty after the
   query cannot hold the (now still) target.
3. **Flooded query, claims, hand-off.**  The query reaches one entry robot and
   floods through the communication graph; every robot it reaches joins.  Each
   searcher picks the goal with the most probability within view per second of
   travel, after removing the areas around goals claimed by neighbours who are
   closer to them.  The first robot to see the target becomes the one
   dispatched to it and tells the others, who return to patrol.

Success is scored as before: the dispatched robot within the success radius of
the true target before the timeout.  Nothing here reads the true target
position except that score.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree

from .dispatch import Dispatcher, DispatchResult, _brake
from .robot import Belief, Robot
from .target import Target

QUERY, MAP, CLAIM, FOUND = "search_query", "search_map", "search_claim", "search_found"
SEARCH_TYPES = (QUERY, MAP, CLAIM, FOUND)


@dataclass
class SearchOptions:
    cell: float = 0.5                 # m, cleared-map resolution
    share_maps: bool = True           # exchange cleared maps (off: each robot uses its own)
    helpers: bool = True              # flood the query (off: the entry robot searches alone)
    claims: bool = True               # avoid neighbours' claimed goals (off: no coordination)
    share_period: float = 1.0         # s between map broadcasts during a search
    clear_period: float = 0.5         # s between cleared-map updates from the sensor
    replan_period: float = 3.0        # s between goal re-selections
    claim_ttl: float = 5.0            # s a neighbour's claim is respected
    travel_offset: float = 2.0        # s added to travel time in the goal score
    found_ttl: float = 3.0            # s without the chaser's heartbeat before others resume the search


@dataclass
class _Search:
    query_id: int
    target: Target
    result: DispatchResult
    t_query: float
    entry: int = -1
    chaser: Optional[int] = None
    found_at: Optional[np.ndarray] = None
    participants: set = field(default_factory=set)
    start_distance: Dict[int, float] = field(default_factory=dict)
    handoffs: int = 0                 # times the chaser failed and the search resumed


@dataclass
class SearchDispatcher(Dispatcher):
    options: SearchOptions = field(default_factory=SearchOptions)
    mean_rest: float = 60.0
    use_line_of_sight: bool = False
    rng: np.random.Generator = field(default_factory=lambda: np.random.default_rng(0))

    # ---- setup ---------------------------------------------------------------
    def bind(self, robots: List[Robot], targets: List[Target]) -> None:
        o, env = self.options, self.env
        nx, ny = int(np.ceil(env.width / o.cell)), int(np.ceil(env.height / o.cell))
        xs, ys = (np.arange(nx) + 0.5) * o.cell, (np.arange(ny) + 0.5) * o.cell
        centres = np.array([(x, y) for y in ys for x in xs])
        # a cell may hold the target if any reachable fine cell lies inside it
        k = max(int(round(o.cell / env.resolution)), 1)
        fine = env.reachable
        valid = np.zeros(len(centres), bool)
        for i, (x, y) in enumerate(centres):
            r0, c0 = int((y - o.cell / 2) / env.resolution), int((x - o.cell / 2) / env.resolution)
            block = fine[max(r0, 0):r0 + k, max(c0, 0):c0 + k]
            valid[i] = block.size > 0 and bool(block.any())
        self._centres, self._valid = centres[valid], None
        self._tree = cKDTree(self._centres)
        n = len(self._centres)
        self._view = max(min(r.sensor_range for r in robots) - 0.71 * o.cell, o.cell)
        pairs = self._tree.query_pairs(self._view, output_type="ndarray")
        if self.use_line_of_sight and len(pairs):     # what a robot standing at a cell would actually see
            seen = np.array([env.line_of_sight(self._centres[a], self._centres[b]) for a, b in pairs], bool)
            pairs = pairs[seen]
        self._goal_ok = np.array([env.is_reachable(c) for c in self._centres], bool)
        rows = np.concatenate([pairs[:, 0], pairs[:, 1], np.arange(n)]) if len(pairs) else np.arange(n)
        cols = np.concatenate([pairs[:, 1], pairs[:, 0], np.arange(n)]) if len(pairs) else np.arange(n)
        self._within_view = csr_matrix((np.ones(len(rows)), (rows, cols)), shape=(n, n))
        self._cleared = {(r.id, tg.id): np.full(n, -np.inf) for r in robots for tg in targets}
        self._joined: Dict[int, Tuple[int, int, float]] = {}       # robot -> (query, target, t_query)
        # robot -> query -> (newest chaser heartbeat heard, target id, query time)
        self._found: Dict[int, Dict[int, Tuple[float, int, float]]] = {}
        self._claims: Dict[int, Dict[int, Tuple[np.ndarray, float, float]]] = {}   # robot -> sender -> claim
        self._goal: Dict[int, Tuple[np.ndarray, float]] = {}
        self._tried: Dict[int, set] = {}                          # robot -> goal cells already tried
        self._last_clear: Dict[int, float] = {}
        self._last_share: Dict[int, float] = {}
        self._robots = {r.id: r for r in robots}
        self.searches: Dict[int, _Search] = {}

    # ---- queries -------------------------------------------------------------
    def query_target(self, target: Target, robots: List[Robot], t: float, assigned=None) -> DispatchResult:
        qid = self._next_query_id
        self._next_query_id += 1
        res = DispatchResult(query_id=qid, target_id=target.id, robot_id=None, t_start=t, policy="search")
        if target.id in self.active:
            res.t_end, res.success, res.reason = t, False, "already_dispatching"
            self.results.append(res)
            return res
        free = [r for r in robots if not r.failed and r.id not in self._joined]
        if not free:
            res.t_end, res.success, res.reason = t, False, "no_robot_available"
            self.results.append(res)
            return res
        entry = free[int(self.rng.integers(len(free)))]
        res.robot_id, res.launched = entry.id, True
        b = entry.beliefs.get(target.id, Belief())
        if b.valid:
            res.belief_error_at_dispatch = float(np.linalg.norm(b.mean - target.position))
        target.pause_relocation()
        s = _Search(qid, target, res, t, entry=entry.id)
        s.start_distance = {r.id: r.distance_travelled for r in robots}
        self.searches[qid] = s
        self.active[target.id] = s
        self._join(entry, qid, target.id, t)
        self.results.append(res)
        return res

    def _join(self, robot: Robot, qid: int, tid: int, t_query: float) -> None:
        self._joined[robot.id] = (qid, tid, t_query)
        self.searches[qid].participants.add(robot.id)
        robot.mode = "search"
        robot.set_path([])
        self._goal.pop(robot.id, None)
        self._tried[robot.id] = set()

    def _leave(self, robot: Robot) -> None:
        self._joined.pop(robot.id, None)
        self._goal.pop(robot.id, None)
        if not robot.failed:
            robot.mode = "patrol"
            robot.set_path([])
            _brake(robot)

    # ---- per robot, after sensing ---------------------------------------------
    def on_sense(self, robot: Robot, obs: Dict[int, Optional[np.ndarray]], msgs: List[dict], t: float) -> None:
        o = self.options
        calls: Dict[int, Tuple[set, dict]] = {}          # query -> (senders heard, message)
        for m in msgs:
            kind = m.get("type")
            if kind == MAP and o.share_maps:
                key = (robot.id, m["target_id"])
                np.maximum(self._cleared[key], m["cleared"], out=self._cleared[key])
            elif kind == CLAIM and o.claims:
                self._claims.setdefault(robot.id, {})[m["sender"]] = (np.asarray(m["goal"]), m["dist"], m["t_sent"])
            elif kind == FOUND:
                qid = m["query_id"]
                known = self._found.setdefault(robot.id, {})
                if qid not in known or m["t_alive"] > known[qid][0]:
                    known[qid] = (m["t_alive"], m["target_id"], m["t_query"])
                if self._joined.get(robot.id, (None,))[0] == qid and t - m["t_alive"] <= o.found_ttl:
                    s = self.searches.get(qid)
                    if s is None or s.chaser != robot.id:
                        self._leave(robot)
            elif kind == QUERY and o.helpers and robot.id not in self._joined:
                s = self.searches.get(m["query_id"])
                if s is not None and s.result.success is None and m["query_id"] not in self._found.get(robot.id, ()):
                    calls.setdefault(m["query_id"], (set(), m))[0].add(m["sender"])
        if calls and robot.id not in self._joined:
            # several open queries: help the one with the fewest searchers heard, so that
            # simultaneous queries share the team instead of all helpers piling onto one
            qid = min(calls, key=lambda q: (len(calls[q][0]), q))
            m = calls[qid][1]
            self._join(robot, qid, m["target_id"], m["t_query"])
        self._resume_if_chaser_silent(robot, t)
        if t - self._last_clear.get(robot.id, -np.inf) >= o.clear_period - 1e-9:
            self._last_clear[robot.id] = t
            self._clear(robot, obs, t)
        j = self._joined.get(robot.id)
        if j is None:
            return
        qid, tid, _ = j
        s = self.searches[qid]
        z = obs.get(tid)
        if z is not None and (s.chaser is None or s.chaser == robot.id):
            if s.chaser is None:
                s.chaser = robot.id
                s.result.robot_id = robot.id
                s.result.selection_reason = ("refound_after_chaser_failure" if s.handoffs else
                                             "found_by_entry" if robot.id == s.entry else "found_by_helper")
                self._found.setdefault(robot.id, {})[qid] = (t, tid, s.t_query)
            if s.found_at is None or np.linalg.norm(z - s.found_at) > robot.waypoint_tol:
                s.found_at = np.asarray(z, float)
                robot.set_path(robot.plan_to(s.found_at, self.env))

    def _resume_if_chaser_silent(self, robot: Robot, t: float) -> None:
        """A robot that knows a query was found but has not heard the chaser's heartbeat for
        found_ttl assumes the chaser is gone, forgets the find and searches again; its
        re-flooded query brings the others back. Uses only what this robot has heard."""
        known = self._found.get(robot.id)
        if not known:
            return
        for qid, (t_alive, tid, t_query) in list(known.items()):
            s = self.searches.get(qid)
            if s is None or s.result.success is not None or s.chaser == robot.id:
                continue
            if t - t_alive > self.options.found_ttl:
                del known[qid]
                if robot.id not in self._joined:
                    self._join(robot, qid, tid, t_query)

    def _clear(self, robot: Robot, obs, t: float) -> None:
        idx = self._tree.query_ball_point(robot.position, self._view)
        if not idx:
            return
        idx = np.asarray(idx)
        if self.use_line_of_sight:
            idx = idx[[self.env.line_of_sight(robot.position, self._centres[i]) for i in idx]]
        for (rid, tid), arr in self._cleared.items():
            if rid != robot.id:
                continue
            z = obs.get(tid)
            keep = idx if z is None else idx[np.linalg.norm(self._centres[idx] - z, axis=1) > 1.0]
            arr[keep] = t

    # ---- per robot, messages ---------------------------------------------------
    def outbox(self, robot: Robot, t: float) -> List[dict]:
        out = []
        for qid, (t_alive, tid, t_query) in self._found.get(robot.id, {}).items():
            s = self.searches.get(qid)
            if s is not None and s.result.success is None:
                if s.chaser == robot.id:             # the chaser's own heartbeat
                    t_alive = t
                    self._found[robot.id][qid] = (t, tid, t_query)
                out.append({"type": FOUND, "sender": robot.id, "query_id": qid, "target_id": tid,
                            "t_query": t_query, "t_alive": t_alive, "t_sent": t})
        j = self._joined.get(robot.id)
        if j is None:
            return out
        qid, tid, t_query = j
        if self.options.helpers:
            out.append({"type": QUERY, "sender": robot.id, "query_id": qid, "target_id": tid,
                        "t_query": t_query, "t_sent": t})
        if self.options.share_maps and t - self._last_share.get(robot.id, -np.inf) >= self.options.share_period - 1e-9:
            self._last_share[robot.id] = t
            out.append({"type": MAP, "sender": robot.id, "target_id": tid, "t_sent": t,
                        "cleared": self._cleared[(robot.id, tid)].astype(np.float32)})
        g = self._goal.get(robot.id)
        if self.options.claims and g is not None:
            out.append({"type": CLAIM, "sender": robot.id, "query_id": qid, "t_sent": t,
                        "goal": g[0].copy(), "dist": float(np.linalg.norm(g[0] - robot.position))})
        return out

    # ---- where to look ---------------------------------------------------------
    def weights(self, robot: Robot, tid: int, t_query: float) -> np.ndarray:
        """Probability per cell that the (still) target is there, as this robot sees it."""
        cleared = self._cleared[(robot.id, tid)]
        n = len(self._centres)
        b = robot.beliefs.get(tid, Belief())
        tau = np.where(np.isfinite(cleared), np.maximum(t_query - cleared, 0.0), np.inf)
        elsewhere = 1.0 - np.exp(-tau / max(self.mean_rest, 1e-6))
        w_else = elsewhere / max(elsewhere.sum(), 1e-12)
        if b.valid and b.cov is not None:
            p = float(np.clip(b.p_stay, 0.0, 1.0))
            cov = np.asarray(b.cov, float) + (self.options.cell ** 2 / 12.0) * np.eye(2)
            d = self._centres - np.asarray(b.mean, float)
            md = np.einsum("ij,jk,ik->i", d, np.linalg.inv(cov), d)
            g = np.exp(-0.5 * md)
            g[cleared > b.last_seen] = 0.0
            g = g / g.sum() if g.sum() > 0 else np.zeros(n)
            if g.sum() == 0:
                p = 0.0
        else:
            p, g = 0.0, np.zeros(n)
        w = p * g + (1.0 - p) * w_else
        w[cleared >= t_query] = 0.0
        return w

    def _choose_goal(self, robot: Robot, tid: int, t_query: float, t: float) -> Optional[np.ndarray]:
        w = self.weights(robot, tid, t_query)
        if self.options.claims:
            for sender, (goal, dist, t_sent) in self._claims.get(robot.id, {}).items():
                if sender == robot.id or t - t_sent > self.options.claim_ttl or sender not in self._joined:
                    continue
                mine = float(np.linalg.norm(goal - robot.position))
                if dist < mine or (dist == mine and sender < robot.id):
                    w[self._tree.query_ball_point(goal, self._view)] = 0.0
        mass = self._within_view @ w
        travel = np.linalg.norm(self._centres - robot.position, axis=1) / max(robot.max_speed, 1e-6)
        score = np.where(self._goal_ok, mass / (travel + self.options.travel_offset), -1.0)
        tried = self._tried.setdefault(robot.id, set())
        if tried:
            score[list(tried)] = -1.0
        for i in np.argsort(-score)[:10]:
            if score[i] <= 0:
                return None
            tried.add(int(i))                   # never the same goal twice: guarantees progress
            path = robot.plan_to(self._centres[i], self.env)
            if path:
                robot.set_path(path)
                self._goal[robot.id] = (self._centres[i].copy(), t)
                return self._centres[i]
        return None

    # ---- bookkeeping, every step -------------------------------------------------
    def step(self, t: float, robots: List[Robot]) -> List[DispatchResult]:
        finished = []
        for qid, s in list(self.searches.items()):
            res = s.result
            if res.success is not None:
                continue
            members = [self._robots[i] for i in s.participants if self._joined.get(i, (None,))[0] == qid]
            chaser = self._robots.get(s.chaser) if s.chaser is not None else None
            if chaser is not None and not chaser.failed and \
                    np.linalg.norm(chaser.position - s.target.position) <= self.success_radius:
                self._end(s, t, True, "reached_target")
            elif t - res.t_start > self.timeout:
                self._end(s, t, False, "timeout")
            elif chaser is not None and chaser.failed:
                # the others notice only through the missing heartbeat (_resume_if_chaser_silent)
                self._joined.pop(chaser.id, None)
                self._goal.pop(chaser.id, None)
                s.chaser, s.found_at, chaser = None, None, None
                s.handoffs += 1
            elif chaser is None and not any(not r.failed for r in members) and \
                    not any(qid in self._found.get(r.id, {}) for r in robots if not r.failed):
                self._end(s, t, False, "robot_failed")
            if res.success is not None:
                finished.append(res)
                continue
            for r in members:
                if r.failed or r.id == s.chaser:
                    continue
                g = self._goal.get(r.id)
                if not r.has_path or g is None or t - g[1] >= self.options.replan_period:
                    self._choose_goal(r, s.target.id, s.t_query, t)
            if chaser is not None and not chaser.has_path and s.found_at is not None and \
                    np.linalg.norm(chaser.position - s.found_at) > chaser.waypoint_tol:
                chaser.set_path(chaser.plan_to(s.found_at, self.env))
        return finished

    def _end(self, s: _Search, t: float, success: bool, reason: str) -> None:
        res = s.result
        res.t_end, res.success, res.reason = t, success, reason
        rid = res.robot_id
        if rid is not None and rid in self._robots:
            r = self._robots[rid]
            res.final_robot_x, res.final_robot_y = map(float, r.position)
            res.distance_travelled = r.distance_travelled - s.start_distance.get(rid, r.distance_travelled)
        res.n_bidders = len(s.participants)
        for i in list(s.participants):
            if self._joined.get(i, (None,))[0] == s.query_id:
                self._leave(self._robots[i])
        for known in self._found.values():
            known.pop(s.query_id, None)
        s.target.resume_relocation()
        self.active.pop(s.target.id, None)
