"""Configurable dispatch policies and model-based endpoint confidence.

Both policies use the same route eligibility. Confidence-constrained selection
minimises planned length among qualifying candidates, falling back to nearest
route if none qualifies. This is not an optimal expected-time policy.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np

from .dispatch import evaluate_dispatch_route
from .planning import path_length


POLICIES = ("nearest_route", "confidence_constrained")


def endpoint_confidence(mean, cov, endpoint, success_radius, arrival_tolerance,
                        p_stay=1.0):
    """Conservative endpoint probability under a Gaussian/elsewhere mixture.

    Let a = R - tolerance - ||endpoint - mean|| and l = lambda_max(P).
    For a >= 0 and l > 0, q = p_stay * (1 - exp(-a^2/(2*l))).
    This uses ||P^(1/2)Z||^2 <= l*||Z||^2 and the chi-square(2) CDF.
    Returns NaN for missing/invalid uncertainty, never treating it as certainty.
    The bound assumes calibrated moments, a stationary target and arrival
    within tolerance. It does not account for encounters along the route.
    """
    try:
        mean, endpoint, cov = (np.asarray(v, dtype=float) for v in (mean, endpoint, cov))
        radius, tolerance, stay = float(success_radius), float(arrival_tolerance), float(p_stay)
    except (TypeError, ValueError):
        return float("nan")
    if mean.shape != (2,) or endpoint.shape != (2,) or cov.shape != (2, 2):
        return float("nan")
    if not all(np.all(np.isfinite(v)) for v in (mean, endpoint, cov, [radius, tolerance, stay])):
        return float("nan")
    if radius < 0 or tolerance < 0 or not 0 <= stay <= 1:
        return float("nan")
    if not np.allclose(cov, cov.T, rtol=1e-10, atol=1e-12):
        return float("nan")
    try:
        eigenvalues = np.linalg.eigvalsh(0.5 * (cov + cov.T))
    except np.linalg.LinAlgError:
        return float("nan")
    if eigenvalues[0] < 0:
        return float("nan")
    remaining = radius - tolerance - float(np.linalg.norm(endpoint - mean))
    if remaining < 0:
        return 0.0
    largest = float(eigenvalues[-1])
    if largest == 0:
        return stay
    # expm1 avoids cancellation for very diffuse beliefs.
    return float(stay * -np.expm1(-0.5 * (remaining / np.sqrt(largest)) ** 2))


@dataclass(frozen=True)
class CandidateScore:
    robot_id: int
    eligibility: str
    planned_path_length: float = float("nan")
    endpoint: Optional[Tuple[float, float]] = None
    confidence: float = float("nan")
    confidence_status: str = "unavailable"
    meets_confidence: bool = False


@dataclass(frozen=True)
class SelectionDecision:
    robot_id: Optional[int]
    policy: str
    reason: str
    fallback: bool
    confidence: float
    threshold: float
    candidates: Tuple[CandidateScore, ...]


@dataclass
class DispatchSelectionPolicy:
    """Callable compatible with Dispatcher.selector; diagnostics are immutable."""
    policy: str = "nearest_route"
    success_radius: float = 1.0
    confidence_threshold: float = 0.9
    use_p_stay: bool = True
    last_decision: Optional[SelectionDecision] = field(default=None, init=False)

    def __post_init__(self):
        if self.policy not in POLICIES:
            raise ValueError(f"unknown dispatch policy: {self.policy!r}")
        if not np.isfinite(self.confidence_threshold) or not 0 <= self.confidence_threshold <= 1:
            raise ValueError("dispatch confidence threshold must be in [0, 1]")
        if not np.isfinite(self.success_radius) or self.success_radius <= 0:
            raise ValueError("dispatch success radius must be positive and finite")
        if not isinstance(self.use_p_stay, bool):
            raise ValueError("dispatch_use_p_stay must be a boolean")

    def score_candidate(self, robot, belief, env):
        status, path = evaluate_dispatch_route(robot, belief, env)
        if status != "eligible":
            return CandidateScore(robot.id, status)
        endpoint = tuple(float(x) for x in (path[-1] if path else robot.position))
        confidence = endpoint_confidence(belief.mean, belief.cov, endpoint,
                                         self.success_radius, robot.waypoint_tol,
                                         belief.p_stay if self.use_p_stay else 1.0)
        known = bool(np.isfinite(confidence))
        return CandidateScore(robot.id, status, path_length([robot.position] + path),
                              endpoint, confidence, "valid" if known else "unknown",
                              known and confidence >= self.confidence_threshold)

    def decide(self, robots, beliefs, target, env):
        # Only the target identifier is used; all other inputs are query-time beliefs/map.
        scores = tuple(self.score_candidate(r, beliefs.get(r.id, {}).get(target.id), env)
                       for r in robots)
        eligible = [s for s in scores if s.eligibility == "eligible"]
        qualifying = [s for s in eligible if s.meets_confidence]
        fallback = self.policy == "confidence_constrained" and bool(eligible) and not qualifying
        pool = qualifying if self.policy == "confidence_constrained" and qualifying else eligible
        selected = min(pool, key=lambda s: (s.planned_path_length, s.robot_id)) if pool else None
        reason = ("no_eligible_candidate" if selected is None else
                  "confidence_unmet_nearest_fallback" if fallback else
                  "shortest_confident_route" if self.policy == "confidence_constrained" else
                  "shortest_route")
        return SelectionDecision(selected.robot_id if selected else None, self.policy, reason,
                                 fallback, selected.confidence if selected else float("nan"),
                                 self.confidence_threshold, scores)

    def __call__(self, robots, beliefs, target, env):
        self.last_decision = self.decide(robots, beliefs, target, env)
        return self.last_decision.robot_id
