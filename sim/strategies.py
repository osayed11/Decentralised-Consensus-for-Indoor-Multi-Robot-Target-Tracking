"""Coordination strategies.

Each timestep the simulation, for every alive robot, calls:
   1. msgs = robot.inbox (delivered since last step; cleared after)
   2. for each target: belief = strategy.update_belief(robot, target_id,
          observation, msgs, t)
   3. strategy.detect_relocation(robot, target_id, observation, belief)
   4. strategy.get_messages_to_send(robot, comm_layer, robots, t)
      -> list of (receiver_id | None for broadcast, payload dict)

All three strategies share the per-robot estimator in ``sim/estimator.py``
(Kalman filter, innovation gating, belief reset) and the message formats in
``sim/messages.py``.
"""
from __future__ import annotations

from dataclasses import fields, replace
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from .comms import COORDINATOR, CommunicationLayer
from .estimator import Estimator, EstimatorConfig, chi2_threshold
from .consensus import (ABSENCE_UPDATES, ENGINES, WEIGHTINGS, truncate_outside_disk, covariance_intersection, fuse_priors_and_sightings,
                        kalman_combine, mahalanobis2, metropolis_weights, trust_weight)
from .messages import (ABSENCE, OBSERVATION, absence_message, belief_contradicted, belief_message,
                       consensus_message, observation_message, for_target, message_to_belief,
                       contradicted_by_absence)
from .robot import Belief, Robot

Message = Tuple[Optional[int], Dict[str, Any]]  # (receiver_id, None=broadcast, or COORDINATOR; payload)


class CoordinationStrategy:
    """Interface. Subclass and override the three methods below."""

    name = "base"

    def reset(self, robots: List[Robot], rng: np.random.Generator) -> None:
        """Called once at the start of each trial."""
        self.rng = rng

    def bind(self, env, use_line_of_sight: bool = False) -> None:
        """Called by the simulation after ``reset``: the map and sensing mode,
        needed to decide whether a believed position is in view."""
        self.env = env
        self.use_line_of_sight = use_line_of_sight

    def detect_absence(self, robot: Robot, target_id: int) -> bool:
        """True if this step's update found the believed position empty
        (no-sighting rule).  Default: never."""
        return False

    def extra_events(self, robot: Robot, target_id: int) -> List[str]:
        """Names of extra events this step's update produced for this robot and
        target (logged by the simulation), e.g. ``neighbour_reset``.  Default: none."""
        return []

    def update_belief(self, robot: Robot, target_id: int, observation: Optional[np.ndarray],
                      neighbor_messages: List[dict], t: float) -> Belief:
        """Returns updated belief (position estimate + confidence/covariance).
        TO BE IMPLEMENTED: independent / centralized / decentralized logic."""
        raise NotImplementedError

    def detect_relocation(self, robot: Robot, target_id: int, observation: Optional[np.ndarray],
                          belief: Belief) -> bool:
        """Innovation gating / relocation detection.
        TO BE IMPLEMENTED. Return True if the target appears to have moved."""
        raise NotImplementedError

    def get_messages_to_send(self, robot: Robot, comm: CommunicationLayer, robots: List[Robot],
                             t: float) -> List[Message]:
        """Returns messages this robot sends this timestep.
        TO BE IMPLEMENTED."""
        raise NotImplementedError

    def coordinator_step(self, inbox: List[dict], comm: CommunicationLayer, robots: List[Robot],
                         t: float) -> List[dict]:
        """Runs on the off-board coordinator once per step while it is up, after
        the robots have sent.  ``inbox`` holds what reached it this step.
        Returns payloads to broadcast to every alive robot (they arrive next
        step).  Only the centralised strategy uses it; default: do nothing."""
        return []


# ---------------------------------------------------------------------------
# Shared base: every strategy runs the same per-robot estimator (sim/estimator.py)
# on its own observations.  The strategies differ only in what they send and how
# they fuse what they receive.
# ---------------------------------------------------------------------------
class _SharedEstimatorBase(CoordinationStrategy):
    """Per-robot Kalman filter with innovation gating and belief reset.

    ``strategy_kwargs`` in the config are passed here, e.g.
    ``{gate_prob: 0.99, process_noise: 0.01, confirm: 3}`` (``gate`` sets the
    chi-square threshold directly and overrides ``gate_prob``), plus the
    no-sighting rule: ``absence`` (on/off), ``absence_view_fraction``; and the
    target model: ``model`` ("imm" resting/carried, default, or "static") with
    ``mean_rest``, ``mean_walk``, ``accel_noise``, ``init_speed_std``,
    ``max_pos_std`` (see ``EstimatorConfig``)."""

    def __init__(self, gate: Optional[float] = None, gate_prob: float = 0.99,
                 process_noise: float = 0.01, confirm: int = 3, absence: bool = True,
                 absence_view_fraction: float = 0.8, absence_update: str = "clear",
                 absence_keep: str = "mixture", absence_floor: Optional[float] = None, **model_kwargs):
        if absence_update not in ABSENCE_UPDATES:
            raise ValueError(f"unknown absence_update {absence_update!r}; expected one of {ABSENCE_UPDATES}")
        if absence_keep not in ("mixture", "mass"):
            raise ValueError(f"unknown absence_keep {absence_keep!r}; expected 'mixture' or 'mass'")
        if absence_floor is None:
            absence_floor = 0.5 if absence_keep == "mixture" else 0.05
        if not 0.0 <= absence_floor <= 1.0:
            raise ValueError("absence_floor must be in [0, 1]")
        self.absence_update, self.absence_keep, self.absence_floor = absence_update, absence_keep, absence_floor
        unknown = sorted(set(model_kwargs) - {f.name for f in fields(EstimatorConfig)})
        if unknown:
            raise ValueError(f"strategy {self.name!r} has no option(s) {unknown}; check the spelling, or "
                             f"whether the option belongs to another strategy (e.g. 'defence' is decentralized only)")
        self._area = 1.0
        self.config = EstimatorConfig(process_noise=process_noise,
                                      gate=gate if gate is not None else chi2_threshold(gate_prob),
                                      confirm=confirm, absence=absence,
                                      absence_view_fraction=absence_view_fraction, **model_kwargs)

    def reset(self, robots, rng):
        super().reset(robots, rng)
        self.estimator = Estimator(self.config)

    def bind(self, env, use_line_of_sight=False):
        super().bind(env, use_line_of_sight)
        if env is not None:
            self._area = max(float(env.reachable.sum()) * env.resolution ** 2, 1e-6)

    def _negative_information(self, belief: Belief, pos, t_obs: float, radius: float) -> Optional[Belief]:
        """Use an empty check (disk ``pos``, ``radius``, made at ``t_obs``) as
        negative information about ``belief``: condition the estimate on the
        target lying outside the disk (moment-matched).  Returns the narrowed
        belief, the same belief if the disk does not touch it, or None if the
        target has more likely been moved elsewhere (the caller clears it).
        Only for a belief with a covariance that is older than the check."""
        if belief.cov is None or t_obs <= belief.last_seen:
            return belief
        survival, g = truncate_outside_disk(belief.mean, belief.cov, pos, radius)
        if survival >= 1.0:
            return belief
        keep = survival
        if self.absence_keep == "mixture":
            # same move model as the trust weight: with prob. q the target is still
            # described by this estimate, else it was moved anywhere in the area A
            q = float(np.exp(-max(0.0, t_obs - belief.last_seen) / self.config.mean_rest))
            moved = (1.0 - q) * max(0.0, 1.0 - np.pi * radius ** 2 / self._area)
            keep = q * survival / (q * survival + moved) if q * survival + moved > 0 else 0.0
        if g is None or keep < self.absence_floor:
            return None
        newer = t_obs > belief.last_absence
        return replace(belief, mean=g[0], cov=g[1] + self.config.min_cov * np.eye(2), source="neighbour_absence",
                       p_stay=float(min(belief.p_stay, keep)) if self.absence_keep == "mixture" else belief.p_stay,
                       last_absence=t_obs if newer else belief.last_absence,
                       absence_pos=np.array(pos, float) if newer else belief.absence_pos,
                       absence_radius=float(radius) if newer else belief.absence_radius)

    def belief_in_view(self, robot: Robot, belief: Belief) -> bool:
        """Was the believed position comfortably in view this step?  Within
        ``absence_view_fraction`` of the sensor range and, if line-of-sight
        sensing is on, not behind a wall (a wall is not an absence)."""
        if not belief.valid:
            return False
        if np.linalg.norm(belief.mean - robot.position) > self.config.absence_view_fraction * robot.sensor_range:
            return False
        env = getattr(self, "env", None)
        if getattr(self, "use_line_of_sight", False) and env is not None:
            return env.line_of_sight(robot.position, belief.mean)
        return True

    def update_belief(self, robot, target_id, observation, neighbor_messages, t):
        prev = robot.beliefs.get(target_id, Belief())
        in_view = observation is None and self.belief_in_view(robot, prev)
        return self.estimator.update(robot.id, target_id, prev, observation, robot.sensor_noise_std, t,
                                     in_view=in_view, view_pos=robot.position,
                                     view_radius=self.config.absence_view_fraction * robot.sensor_range)

    def detect_relocation(self, robot, target_id, observation, belief):
        return self.estimator.relocation_detected(robot.id, target_id)

    def detect_absence(self, robot, target_id):
        return self.estimator.absence_detected(robot.id, target_id)

    def get_messages_to_send(self, robot, comm, robots, t):
        return []


class IndependentStrategy(_SharedEstimatorBase):
    """Each robot tracks on its own; no communication.  Complete as it is."""
    name = "independent"


class CentralizedStrategy(_SharedEstimatorBase):
    """Off-board fusion via COORDINATOR, with independent local fallback.

    Raw observations are fused once at the server. Clients adopt fresh server
    posteriors without feeding correlated evidence into their local filters.
    Absence reports invalidate matching stale beliefs in both directions.
    """
    name = "centralized"

    def reset(self, robots, rng):
        super().reset(robots, rng)
        self._robot_ids = {r.id for r in robots}
        self._local = {}
        self._hub = {}
        self._received = {}
        self._processed = {}
        self._detected = {}
        self._absent = {}

    def _empty_area_contradicts(self, pos, last_seen, checked_pos, checked_at, radius):
        if not contradicted_by_absence(pos, last_seen, checked_pos, checked_at, radius):
            return False
        env = getattr(self, 'env', None)
        return not (getattr(self, 'use_line_of_sight', False) and env is not None
                    and not env.line_of_sight(checked_pos, pos))

    def _los_blocked(self, checked_pos, pos) -> bool:
        env = getattr(self, 'env', None)
        return bool(getattr(self, 'use_line_of_sight', False) and env is not None
                    and not env.line_of_sight(checked_pos, pos))

    def _belief_contradicted(self, pos, last_seen, belief):
        return (belief.absence_pos is not None and self._empty_area_contradicts(
            pos, last_seen, belief.absence_pos, belief.last_absence, belief.absence_radius))

    def _receive_absence(self, belief, msg):
        if self.absence_update == "truncate" and belief.valid:
            if msg['t_obs'] <= belief.last_absence or self._los_blocked(msg['pos'], belief.mean):
                return belief                     # a check already used, or a wall rather than an empty room
            narrowed = self._negative_information(belief, msg['pos'], msg['t_obs'], msg['radius'])
            if narrowed is not None:
                return narrowed
            return Estimator.apply_absence(belief, msg['t_obs'], msg['pos'], msg['radius'])
        if belief.valid and self._empty_area_contradicts(
                belief.mean, belief.last_seen, msg['pos'], msg['t_obs'], msg['radius']):
            return Estimator.apply_absence(belief, msg['t_obs'], msg['pos'], msg['radius'])
        if msg['t_obs'] > belief.last_absence:
            return replace(belief, last_absence=msg['t_obs'],
                           absence_pos=np.array(msg['pos'], dtype=float), absence_radius=msg['radius'])
        return belief

    def update_belief(self, robot, target_id, observation, neighbor_messages, t):
        key = (robot.id, target_id)
        # Recovery may explicitly clear public beliefs; do not resurrect hidden state.
        if target_id not in robot.beliefs and key in self._local:
            self._local.pop(key, None)
            self._received.pop(key, None)
        prev = self._local.get(key, Belief())
        local = self.estimator.update(
            robot.id, target_id, prev, observation, robot.sensor_noise_std, t,
            in_view=observation is None and self.belief_in_view(robot, prev),
            view_pos=robot.position,
            view_radius=self.config.absence_view_fraction * robot.sensor_range)
        self._detected[key] = self.estimator.relocation_detected(*key)
        self._absent[key] = self.estimator.absence_detected(*key)
        cached = self._received.get(key, Belief())
        for msg in for_target(neighbor_messages, target_id, ABSENCE):
            if self.config.absence and msg['sender'] == COORDINATOR and msg['t_obs'] <= msg['t_sent'] <= t:
                local = self._receive_absence(local, msg)
                cached = self._receive_absence(cached, msg)
        for msg in sorted(for_target(neighbor_messages, target_id), key=lambda m: m['t_sent']):
            if (msg['sender'] == COORDINATOR and msg['last_seen'] <= msg['t_sent'] <= t
                    and msg['t_sent'] > cached.timestamp
                    and msg['last_seen'] >= cached.last_seen
                    and not self._belief_contradicted(msg['mean'], msg['last_seen'], local)
                    and not self._belief_contradicted(msg['mean'], msg['last_seen'], cached)):
                cached = message_to_belief(msg)
        if cached.valid and self._belief_contradicted(cached.mean, cached.last_seen, local):
            cached = self.estimator.apply_absence(cached, local.last_absence,
                                                  local.absence_pos, local.absence_radius)
        selected = cached if cached.valid and (not local.valid or cached.last_seen >= local.last_seen) else local
        # A robot can inspect a server-provided position even without its own prior sighting.
        if (self.config.absence and observation is None and self.belief_in_view(robot, selected)):
            checked = self.estimator.update(
                robot.id, target_id, selected, None, robot.sensor_noise_std, t,
                in_view=True, view_pos=robot.position,
                view_radius=self.config.absence_view_fraction * robot.sensor_range)
            msg = absence_message(robot.id, target_id, checked, t)
            local = self._receive_absence(local, msg)
            cached = self._receive_absence(cached, msg)
            selected = checked
            self._absent[key] = True
        self._local[key], self._received[key] = local, cached
        return replace(self.estimator.predict(selected, t), reset_count=local.reset_count)

    def detect_relocation(self, robot, target_id, observation, belief):
        return self._detected.get((robot.id, target_id), False)

    def detect_absence(self, robot, target_id):
        return self._absent.get((robot.id, target_id), False)

    def get_messages_to_send(self, robot, comm, robots, t):
        if robot.failed:
            return []
        out = [(COORDINATOR, observation_message(robot.id, tid, z, robot.sensor_noise_std, t))
               for tid, z in robot.last_observations.items() if z is not None]
        for tid, belief in robot.beliefs.items():
            if self.config.absence and not belief.valid and belief.absence_pos is not None:
                out.append((COORDINATOR, absence_message(robot.id, tid, belief, t)))
        return out

    def coordinator_step(self, inbox, comm, robots, t):
        if not comm.coordinator_up:
            return []
        accepted = [m for m in inbox if m.get('type') in (OBSERVATION, ABSENCE)
                    and m.get('sender') in self._robot_ids and m['t_obs'] <= m['t_sent'] <= t]
        for msg in sorted(accepted, key=lambda m: (m['t_obs'], m['sender'], m['type'])):
            tid, when = msg['target_id'], msg['t_obs']
            origin = (msg['sender'], tid, msg['type'])
            if when <= self._processed.get(origin, -np.inf):
                continue
            self._processed[origin] = when
            belief = self._hub.get(tid, Belief())
            if msg['type'] == ABSENCE:
                if self.config.absence:
                    belief = self._receive_absence(belief, msg)
            elif when >= belief.timestamp and not self._belief_contradicted(msg['z'], when, belief):
                noise_std = max(msg['noise_std'], np.sqrt(self.config.min_cov))
                belief = self.estimator.update(COORDINATOR, tid, belief, msg['z'], noise_std, when)
            self._hub[tid] = belief
        out = []
        for tid, belief in self._hub.items():
            if belief.valid:
                out.append(belief_message(COORDINATOR, tid, self.estimator.predict(belief, t), t))
            elif belief.absence_pos is not None:
                out.append(absence_message(COORDINATOR, tid, belief, t))
        return out


class DecentralizedConsensusStrategy(_SharedEstimatorBase):
    """Hybrid consensus: neighbours exchange estimates and fuse them with an
    information-weighted consensus step, after a relocation-aware layer decides
    how much to trust each one.  See ``sim/consensus.py`` and
    ``docs/hybrid-consensus-method.md``.

    Each step, for each robot and target:

    1. **Neighbours' empty checks.**  If a neighbour found empty the area my
       estimate points at, after my last sighting, my estimate is cleared.
    2. **Local filter.**  The shared estimator predicts and processes my own
       sighting, giving my prior (before the sighting), whether the sighting
       was accepted, and the velocity / moving probability.
    3. **Neighbours' estimates** (sent last step) are predicted to now; any that
       points into an area I found empty after its sighting is dropped.
    4. **Relocation-aware layer.**  The reference is the estimate or sighting
       resting on the newest sighting.  Fresh sightings are gated against it
       (chi-square, as for my own sightings); priors get a trust weight in
       [0, 1] (``weighting``).  Priors below ``trust_floor`` are dropped; if
       that drops mine, I have in effect reset to my neighbours' newer
       information (logged as ``neighbour_reset``).
    5. **Fusion** (``engine``): by default, trust-weighted Metropolis average
       of the priors in information form, plus every kept sighting added once.
    6. **Broadcast** my fused estimate WITHOUT my own fresh sighting, and that
       sighting separately (so each receiver adds it once and information
       moves one hop per step), or my empty check if my estimate is cleared.

    With no usable neighbour information the result is exactly the local
    filter, so an isolated robot behaves like the independent strategy.

    Options (``strategy_kwargs``), besides the shared estimator's:
      engine        "icf_ms" (default) | "icf" (literal single-round ICF) | "ci"
      weighting     "soft" (default) | "hard" | "none"
      share_absence True: act on neighbours' empty checks
      absence_update "truncate" (default): remove the empty disk from the
                    estimate (negative information) | "clear": forget the
                    estimate if its mean is in the disk
      absence_keep  with truncate, when to clear instead: "mixture" (default)
                    if P(estimate still describes the target | empty check)
                    < absence_floor (0.5), using the trust weight's move
                    model | "mass" if less than absence_floor (0.05) of
                    its mass survives
      trust_floor   0.01: priors trusted less than this are dropped
      share_velocity True: adopt the velocity / mode of a neighbour that saw
                    the target more recently than my own filter
      defence       True: check each neighbour's own sightings against what I see
                    and against how far the target could have moved, ignore the
                    ones that fail, and any neighbour caught ``strike_limit`` times in
                    ``strike_window`` s (a compromised robot faking a relocation);
                    ``max_target_speed`` (3 m/s) bounds the travel
      broadcast_period 0: seconds between estimate broadcasts (0 = every step);
                    fresh sightings are always sent at once
    """
    name = "decentralized"

    def __init__(self, engine: str = "icf_ms", weighting: str = "soft", share_absence: bool = True,
                 absence_update: str = "truncate", trust_floor: float = 0.01,
                 broadcast_period: float = 0.0, share_velocity: bool = True, advance_sightings: bool = True, defence: bool = True,
                 strike_limit: int = 3, strike_window: float = 10.0, max_target_speed: float = 3.0, accuse_quorum: int = 2, **kwargs):
        if engine not in ENGINES:
            raise ValueError(f"unknown engine {engine!r}; expected one of {ENGINES}")
        if weighting not in WEIGHTINGS:
            raise ValueError(f"unknown weighting {weighting!r}; expected one of {WEIGHTINGS}")
        if not 0.0 <= trust_floor < 1.0:
            raise ValueError("trust_floor must be in [0, 1)")
        if broadcast_period < 0:
            raise ValueError("broadcast_period must be >= 0")
        super().__init__(absence_update=absence_update, **kwargs)
        self.broadcast_period = float(broadcast_period)
        self.share_velocity = bool(share_velocity)
        self.advance_sightings = bool(advance_sightings)
        self.defence = bool(defence)
        self.strike_limit, self.strike_window = int(strike_limit), float(strike_window)
        self.max_target_speed = float(max_target_speed)
        self.accuse_quorum = int(accuse_quorum)
        self._accusations: Dict[Tuple[int, int], Dict[int, float]] = {}   # (me, suspect) -> accuser -> time
        self._strikes: Dict[Tuple[int, int, int], List[float]] = {}
        self._last_prior_sent: Dict[Tuple[int, int], float] = {}
        self.engine, self.weighting = engine, weighting
        self.share_absence, self.trust_floor = share_absence, trust_floor

    def reset(self, robots, rng):
        super().reset(robots, rng)
        self._robots = robots
        self._out: Dict[Tuple[int, int], dict] = {}     # what each robot broadcasts this step
        self._degree: Dict[int, int] = {}               # robots heard from this step
        self._applied: Dict[Tuple[int, int], set] = {}  # neighbour checks already used (sender, t_obs)
        self._last_prior_sent = {}
        self._strikes = {}
        self._accusations = {}
        self._events: Dict[Tuple[int, int], List[str]] = {}

    def extra_events(self, robot, target_id):
        return self._events.get((robot.id, target_id), [])

    # -- step 1: neighbours' empty checks -------------------------------------
    @staticmethod
    def _clear_by_absence(belief: Belief, msg: dict) -> Belief:
        newer = msg["t_obs"] > belief.last_absence
        return replace(belief, mean=None, cov=None, velocity=None, p_moving=float("nan"), imm=None,
                       source="neighbour_absence",
                       last_absence=msg["t_obs"] if newer else belief.last_absence,
                       absence_pos=np.array(msg["pos"], float) if newer else belief.absence_pos,
                       absence_radius=float(msg["radius"]) if newer else belief.absence_radius)

    def _truncate_by_absence(self, key, belief: Belief, msg: dict, events: List[str]) -> Belief:
        """A neighbour's empty check as negative information.  Each check is
        used once; clears the estimate if the target has likely been moved."""
        applied = self._applied.setdefault(key, set())
        tag = (msg["sender"], float(msg["t_obs"]))
        if tag in applied or msg["t_obs"] <= belief.last_seen or belief.cov is None:
            return belief
        applied.add(tag)
        if len(applied) > 64:          # forget checks that can no longer apply
            applied.intersection_update({a for a in applied if a[1] > belief.last_seen})
        out = self._negative_information(belief, msg["pos"], msg["t_obs"], msg["radius"])
        if out is None:
            events.append("neighbour_absence")
            return self._clear_by_absence(belief, msg)
        if out is not belief:
            events.append("neighbour_absence_truncate")
        return out

    def _accused_by(self, robot_id: int, t: float) -> List[int]:
        """Neighbours I have caught myself (strikes from my own evidence)."""
        return sorted({j for (i, j, _), log in self._strikes.items()
                       if i == robot_id and sum(t - x <= self.strike_window for x in log) >= self.strike_limit})

    def _contradicted(self, robot, claim, cov, lag, own_sight) -> bool:
        """A neighbour's fresh claim "the target is at ``claim``" against what I
        see now: provably false if my own sighting is far from it (there is one
        target), or if I could see that spot and saw no target there."""
        cfg = self.config
        if own_sight is not None:
            z, R, _ = own_sight
            S = np.asarray(R, float) + np.asarray(cov, float) + (cfg.init_speed_std * lag) ** 2 * np.eye(2)
            return mahalanobis2(np.asarray(claim, float) - z, S) > cfg.gate
        std = float(np.sqrt(np.trace(np.asarray(cov, float)) / 2))
        return std <= 1.0 and self.belief_in_view(robot, Belief(mean=np.asarray(claim, float)))

    def _impossible(self, claim, R, t_obs, local) -> bool:
        """The claim puts the target further from my current estimate than it
        could have travelled since that estimate was last confirmed by a
        sighting (``max_target_speed``): a fabricated relocation."""
        if not local.valid or local.cov is None or not np.isfinite(local.last_seen):
            return False
        reach = self.max_target_speed * max(0.0, t_obs - local.last_seen)
        slack = 3.0 * float(np.sqrt(np.linalg.eigvalsh(np.asarray(local.cov, float) + np.asarray(R, float)).max()))
        return float(np.linalg.norm(np.asarray(claim, float) - local.mean)) > reach + slack

    def _distrusted(self, robot, sender, target_id, m, own_sight, local, t, events) -> bool:
        """Check a neighbour's first-hand claim (its own sighting) for provable
        falsehood: too far from me to have been sensed by anyone within comm range,
        contradicting what I see (see ``_contradicted``) or too far
        from my estimate to be reached since it was last confirmed.  A caught
        message is ignored at once; a sender caught ``strike_limit`` times in
        ``strike_window`` s is ignored altogether.  Second-hand claims
        (forwarded estimates) are not held against the sender: an honest relay
        may be passing on a lie."""
        fresh = 0.35                                   # s: older claims are legitimately stale
        caught = False
        if m.get("z") is not None and t - m["t_obs"] <= fresh:
            out_of_reach = float(np.linalg.norm(np.asarray(m["z"], float) - robot.position)) > \
                robot.comm_range + robot.sensor_range + 0.5      # the sender is within comm range of me
            caught = (out_of_reach
                      or self._contradicted(robot, m["z"], m["R"], max(0.0, t - m["t_obs"]), own_sight)
                      or self._impossible(m["z"], m["R"], m["t_obs"], local))
        key = (robot.id, sender, target_id)
        log = [x for x in self._strikes.get(key, []) if t - x <= self.strike_window]
        if caught:
            log.append(t)
        self._strikes[key] = log
        for suspect in m.get("accused", ()):            # others' verified accusations
            if suspect != robot.id and suspect != sender:
                self._accusations.setdefault((robot.id, int(suspect)), {})[sender] = t
        accusers = {a for a, ta in self._accusations.get((robot.id, sender), {}).items()
                    if t - ta <= self.strike_window and a != sender}
        ignored = caught or len(log) >= self.strike_limit or len(accusers) >= self.accuse_quorum
        if ignored:
            events.append("neighbour_ignored")
        return ignored

    def update_belief(self, robot, target_id, observation, neighbor_messages, t):
        key = (robot.id, target_id)
        events: List[str] = []
        self._events[key] = events
        cfg = self.config
        self._degree[robot.id] = len({m["sender"] for m in neighbor_messages if "sender" in m})
        prev = robot.beliefs.get(target_id, Belief())

        # 1. neighbours' empty checks
        if self.share_absence:
            for a in for_target(neighbor_messages, target_id, ABSENCE):
                if not prev.valid:
                    break
                if self.absence_update == "clear":
                    if contradicted_by_absence(prev.mean, prev.last_seen, a["pos"], a["t_obs"], a["radius"]):
                        prev = self._clear_by_absence(prev, a)
                        events.append("neighbour_absence")
                    continue
                prev = self._truncate_by_absence(key, prev, a, events)

        # 2. local filter (predict, then update at the same time stamp)
        sighted = observation is not None
        in_view = not sighted and self.belief_in_view(robot, prev)
        prior = self.estimator.predict(prev, t, sighted=sighted)
        n_dec = len(self.estimator.decisions)
        local = self.estimator.update(robot.id, target_id, prior, observation, robot.sensor_noise_std, t,
                                      in_view=in_view, view_pos=robot.position,
                                      view_radius=cfg.absence_view_fraction * robot.sensor_range)
        own_reset = self.estimator.relocation_detected(*key)
        own_absence = self.estimator.absence_detected(*key)
        own_prior = prior if (prior.valid and prior.cov is not None and not own_reset and not own_absence) else None
        own_sight = None
        if sighted and local.valid:
            decided = len(self.estimator.decisions) > n_dec
            accepted = (not decided) or own_reset or not self.estimator.decisions[-1].outlier
            if accepted:
                R = max(robot.sensor_noise_std ** 2, cfg.min_cov) * np.eye(2)
                own_sight = (np.asarray(observation, float), R, t)
        self._out[key] = {"prior": own_prior, "sighting": own_sight}

        # 3. neighbours' estimates, predicted to now
        nb_priors, nb_sights = [], []    # (sender, Belief) / (sender, z, R, t_obs)
        for m in for_target(neighbor_messages, target_id):
            if not m.get("consensus"):
                continue
            j = m["sender"]
            if self.defence and self._distrusted(robot, j, target_id, m, own_sight, local, t, events):
                continue
            if m.get("mean") is not None:
                b = Belief(mean=np.array(m["mean"], float), cov=np.array(m["cov"], float),
                           timestamp=m["t_sent"], last_seen=m["last_seen"], source="msg",
                           velocity=None if m.get("velocity") is None else np.array(m["velocity"], float),
                           p_moving=m.get("p_moving", float("nan")), p_stay=float(m.get("p_stay", 1.0)))
                b = self.estimator.predict(b, t)
                if not belief_contradicted(b.mean, b.last_seen, local):
                    nb_priors.append((j, b, m.get("degree", 0)))
            if m.get("z") is not None:
                lag = max(0.0, t - m["t_obs"])     # the target may have moved since
                R = np.array(m["R"], float) + (cfg.init_speed_std * lag) ** 2 * np.eye(2)
                z = np.array(m["z"], float)
                if self.advance_sightings and lag > 0:
                    # carry the sighting forward by the velocity I know of (the
                    # sender's if it came along, else mine) so it is not a step behind
                    v = m.get("velocity")
                    if v is None and local.valid:
                        v = local.velocity
                    if v is not None:
                        z = z + lag * np.asarray(v, float)
                nb_sights.append((j, z, R, m["t_obs"], m.get("degree", 0)))
        if not nb_priors and not nb_sights:
            return local

        # 4. relocation-aware layer: reference, gated sightings, trust weights
        items = []   # (seen, is_sighting, is_own, mean, cov)
        if own_prior is not None:
            items.append((own_prior.last_seen, False, True, own_prior.mean, own_prior.cov))
        if own_sight is not None:
            items.append((own_sight[2], True, True, own_sight[0], own_sight[1]))
        items += [(b.last_seen, False, False, b.mean, b.cov) for _, b, _ in nb_priors]
        items += [(ts, True, False, z, R) for _, z, R, ts, _ in nb_sights]
        ref = max(items, key=lambda it: (it[0], it[1], it[2]))
        if self.defence and local.valid and not own_reset and own_sight is None:
            # several equally fresh, conflicting claims and nothing of my own to
            # check them against: take the one that continues my own track
            newest = [it for it in items if it[0] >= ref[0] - 0.35]
            if len(newest) > 1:
                ref = min(newest, key=lambda it: float(np.linalg.norm(np.asarray(it[3], float) - local.mean)))
        ref_g, ref_seen = (ref[3], ref[4]), ref[0]

        def trust(mean, cov, seen):
            return trust_weight((mean, cov), seen, ref_g, ref_seen, mode=self.weighting,
                                mean_rest=cfg.mean_rest, area=self._area, gate=cfg.gate)

        def sighting_ok(z, R):
            return mahalanobis2(z - ref_g[0], R + ref_g[1]) <= cfg.gate

        w_self, w_nb = metropolis_weights(self._degree[robot.id],
                                          {j: d for j, _, d in nb_priors} | {j: d for j, *_, d in nb_sights})
        priors, sights, posts = [], [], []           # (weight, mean, cov)
        pi_own = None
        if own_prior is not None:
            pi_own = trust(own_prior.mean, own_prior.cov, own_prior.last_seen)
            if pi_own >= self.trust_floor:
                priors.append((w_self * pi_own, own_prior.mean, own_prior.cov, "own"))
        if own_sight is not None and sighting_ok(own_sight[0], own_sight[1]):
            sights.append((w_self, own_sight[0], own_sight[1], "own"))
        for j, b, _ in nb_priors:
            pi = trust(b.mean, b.cov, b.last_seen)
            if pi >= self.trust_floor:
                priors.append((w_nb[j] * pi, b.mean, b.cov, j))
        for j, z, R, _, _ in nb_sights:
            if sighting_ok(z, R):
                sights.append((w_nb[j], z, R, j))
        if not any(p[3] != "own" for p in priors) and not any(s[3] != "own" for s in sights):
            return local                              # nothing usable from neighbours
        neighbour_reset = own_prior is not None and (pi_own is None or pi_own < self.trust_floor)

        # 5. fusion
        fused = self._fuse(priors, sights)
        if fused is None:
            return local
        # What I forward next: the fused estimate WITHOUT my own fresh sighting
        # (that one travels separately), so information moves one hop per step
        # and no receiver gets a sighting twice.
        if own_sight is not None and any(s[3] == "own" for s in sights):
            fwd = self._fuse(priors, [s for s in sights if s[3] != "own"])
        else:
            fwd = fused
        if fwd is not None:
            self._out[key]["prior"] = Belief(mean=fwd[0], cov=fwd[1] + cfg.min_cov * np.eye(2), timestamp=t,
                                             last_seen=max(self._seen_of(priors, items, nb_priors, own_prior)
                                                           + self._sight_times(sights, nb_sights, own_sight, exclude_own=True)),
                                             source="consensus", velocity=local.velocity, p_moving=local.p_moving,
                                             p_stay=self._stay_weight(priors, own_prior, nb_priors,
                                                                      any(x[3] != "own" for x in sights), local.p_stay))

        # 6. write back: fused position; velocity / mode from my filter, or from
        #    the reference if I reset to my neighbours' information
        seen = max(self._seen_of(priors, items, nb_priors, own_prior) + self._sight_times(sights, nb_sights, own_sight))
        base = local
        if neighbour_reset or not local.valid:
            ref_prior = next((b for _, b, _ in nb_priors if b.last_seen == ref_seen), None)
            base = replace(local, imm=None,
                           velocity=None if ref_prior is None else ref_prior.velocity,
                           p_moving=float("nan") if ref_prior is None else ref_prior.p_moving)
        elif self.share_velocity:
            # A neighbour that has seen the target more recently than my own
            # filter has also learnt its velocity; my filter only ever saw the
            # position change, so adopt theirs (otherwise my estimate lags a
            # carried target while claiming a tight covariance).
            mine = own_prior.last_seen if own_prior is not None else -np.inf
            kept = {p[3] for p in priors}
            newer = [b for j, b, _ in nb_priors if j in kept and b.last_seen > mine + 1e-9
                     and b.velocity is not None and np.isfinite(b.p_moving)]
            if newer:
                src = max(newer, key=lambda b: b.last_seen)
                base = replace(local, imm=None, velocity=src.velocity, p_moving=src.p_moving)
        if neighbour_reset:
            events.append("neighbour_reset")
        mean, cov = fused
        cov = 0.5 * (cov + cov.T) + cfg.min_cov * np.eye(2)
        # weight of the Gaussian: a fresh sighting pins the position; otherwise
        # the weighted average of the priors it was built from
        p_stay = self._stay_weight(priors, own_prior, nb_priors, bool(sights), local.p_stay)
        return replace(base, mean=mean, cov=cov, timestamp=t, p_stay=p_stay, last_seen=max(seen, local.last_seen if local.valid else -np.inf),
                       source="consensus")

    @staticmethod
    def _stay_weight(priors, own_prior, nb_priors, has_sighting: bool, default: float) -> float:
        """Probability that the fused Gaussian still describes the target (it
        has not been moved): 1 with a fresh sighting, else the average of the
        priors' own weights, weighted as they were fused."""
        if has_sighting:
            return 1.0
        by_src = {j: b.p_stay for j, b, _ in nb_priors}
        num = den = 0.0
        for w, _, _, src in priors:
            p = own_prior.p_stay if src == "own" else by_src.get(src, 1.0)
            num, den = num + w * p, den + w
        return num / den if den > 0 else default

    def _fuse(self, priors, sights):
        """Fuse (weight, mean, cov, source) priors and (weight, z, R, source)
        sightings with the configured engine.  Returns (mean, cov) or None."""
        if self.engine == "icf_ms":
            return fuse_priors_and_sightings([p[:3] for p in priors], [(1.0, z, R) for _, z, R, _ in sights])
        if self.engine == "icf":
            alive = max(1, sum(not r.failed for r in self._robots))
            return fuse_priors_and_sightings([p[:3] for p in priors], [(w, z, R) for w, z, R, _ in sights],
                                             sighting_scale=alive)
        # "ci": covariance intersection of posteriors (each robot's prior plus its own sighting)
        by_src: Dict[Any, dict] = {}
        for w, m, P, src in priors:
            by_src.setdefault(src, {})["prior"] = (w, m, P)
        for w, z, R, src in sights:
            by_src.setdefault(src, {})["sight"] = (w, z, R)
        ests = []
        for d in by_src.values():
            post = kalman_combine(d["prior"][1:] if "prior" in d else None, d["sight"][1:] if "sight" in d else None)
            w = d["prior"][0] if "prior" in d else d["sight"][0]
            if post is not None:
                ests.append((w, post[0], post[1]))
        return covariance_intersection(ests)

    @staticmethod
    def _seen_of(priors, items, nb_priors, own_prior):
        """Sighting times behind the kept priors."""
        out = [-np.inf]
        kept = {p[3] for p in priors}
        if "own" in kept and own_prior is not None:
            out.append(own_prior.last_seen)
        out += [b.last_seen for j, b, _ in nb_priors if j in kept]
        return out

    @staticmethod
    def _sight_times(sights, nb_sights, own_sight, exclude_own=False):
        kept = {s[3] for s in sights}
        out = [ts for j, _, _, ts, _ in nb_sights if j in kept]
        if not exclude_own and "own" in kept and own_sight is not None:
            out.append(own_sight[2])
        return out

    def get_messages_to_send(self, robot, comm, robots, t):
        """Broadcast my prior and accepted sighting for each target, or, if my
        estimate is cleared and I have neither, my empty check."""
        out = []
        for target_id, belief in robot.beliefs.items():
            o = self._out.get((robot.id, target_id))
            if o is None and belief.valid and belief.cov is not None:
                o = {"prior": belief, "sighting": None}    # not updated yet this run: share what I hold
            o = o or {}
            # event-triggered sightings always go out; the (larger) estimate and
            # empty checks only every ``broadcast_period`` seconds (0 = every step)
            key = (robot.id, target_id)
            due = t - self._last_prior_sent.get(key, -np.inf) >= self.broadcast_period - 1e-9
            prior = o.get("prior") if due else None
            sight = o.get("sighting")
            if prior is not None or sight is not None:
                if prior is not None:
                    self._last_prior_sent[key] = t
                msg = consensus_message(robot.id, target_id, prior, sight, self._degree.get(robot.id, 0), t)
                if self.defence:
                    accused = self._accused_by(robot.id, t)
                    if accused:
                        msg["accused"] = accused
                out.append((None, msg))
            elif not belief.valid and belief.absence_pos is not None and due:
                self._last_prior_sent[key] = t
                out.append((None, absence_message(robot.id, target_id, belief, t)))
        return out


class KCFStrategy(_SharedEstimatorBase):
    """Kalman Consensus Filter baseline (Olfati-Saber 2007), for comparison.

    Each robot runs the shared local filter, then, with the neighbours' messages:
    1. adds the neighbours' fresh sightings as information (measurement fusion
       over the neighbourhood, as in the KCF);
    2. adds the consensus term  eps * P/(1+|P|_F) * sum_j (x_j - x_i)  on the
       estimates, with eps = 1/(1+degree).
    Neighbours' estimates are used as they are, with no relocation handling, no
    empty-check sharing and no protection against counting a sighting twice
    (the broadcast posterior already contains the sender's own sighting).  A robot
    with no estimate adopts the information-weighted average of its neighbours'.
    """
    name = "kcf"

    def reset(self, robots, rng):
        super().reset(robots, rng)
        self._out: Dict[Tuple[int, int], dict] = {}
        self._degree: Dict[int, int] = {}

    def update_belief(self, robot, target_id, observation, neighbor_messages, t):
        key = (robot.id, target_id)
        prev = robot.beliefs.get(target_id, Belief())
        in_view = observation is None and self.belief_in_view(robot, prev)
        local = self.estimator.update(robot.id, target_id, prev, observation, robot.sensor_noise_std, t,
                                      in_view=in_view, view_pos=robot.position,
                                      view_radius=self.config.absence_view_fraction * robot.sensor_range)
        self._degree[robot.id] = len({m["sender"] for m in neighbor_messages if "sender" in m})
        sight = None
        if observation is not None and local.valid:
            sight = (np.asarray(observation, float),
                     max(robot.sensor_noise_std ** 2, self.config.min_cov) * np.eye(2), t)
        result = local
        nb_est, nb_sights = [], []
        for m in for_target(neighbor_messages, target_id):
            if not m.get("consensus"):
                continue
            if m.get("mean") is not None:
                b = Belief(mean=np.array(m["mean"], float), cov=np.array(m["cov"], float), timestamp=m["t_sent"],
                           last_seen=m["last_seen"], source="msg",
                           velocity=None if m.get("velocity") is None else np.array(m["velocity"], float),
                           p_moving=m.get("p_moving", float("nan")))
                nb_est.append(self.estimator.predict(b, t))
            if m.get("z") is not None:
                nb_sights.append((np.array(m["z"], float), np.array(m["R"], float)))
        if nb_est or nb_sights:
            if local.valid:
                Y = np.linalg.inv(local.cov)
                y = Y @ local.mean
            else:
                Y, y = np.zeros((2, 2)), np.zeros(2)
                for b in nb_est:                     # initialise from the neighbours' estimates
                    Yi = np.linalg.inv(b.cov)
                    Y, y = Y + Yi, y + Yi @ b.mean
                nb_est = []
            for z, R in nb_sights:                   # neighbourhood measurement fusion
                Ri = np.linalg.inv(R)
                Y, y = Y + Ri, y + Ri @ z
            if np.any(Y):
                P = np.linalg.inv(Y)
                x = P @ y
                if nb_est:
                    eps = 1.0 / (1.0 + len(nb_est))
                    x = x + eps * P / (1.0 + np.linalg.norm(P)) @ sum(b.mean - x for b in nb_est)
                P = 0.5 * (P + P.T) + self.config.min_cov * np.eye(2)
                result = replace(local, mean=x, cov=P, timestamp=t, source="kcf",
                                 last_seen=max([local.last_seen] + [b.last_seen for b in nb_est]))
        self._out[key] = {"prior": result if result.valid and result.cov is not None else None, "sighting": sight}
        return result

    def get_messages_to_send(self, robot, comm, robots, t):
        out = []
        for target_id, belief in robot.beliefs.items():
            o = self._out.get((robot.id, target_id)) or {}
            if o.get("prior") is not None or o.get("sighting") is not None:
                out.append((None, consensus_message(robot.id, target_id, o.get("prior"), o.get("sighting"),
                                                    self._degree.get(robot.id, 0), t)))
        return out


STRATEGIES = {
    IndependentStrategy.name: IndependentStrategy,
    CentralizedStrategy.name: CentralizedStrategy,
    DecentralizedConsensusStrategy.name: DecentralizedConsensusStrategy,
    KCFStrategy.name: KCFStrategy,
}


def make_strategy(name: str, **kwargs) -> CoordinationStrategy:
    try:
        return STRATEGIES[name](**kwargs)
    except KeyError:
        raise ValueError(f"unknown strategy {name!r}; choose from {list(STRATEGIES)}")
