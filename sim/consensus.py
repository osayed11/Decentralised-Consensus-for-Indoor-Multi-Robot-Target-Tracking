"""Decentralised consensus: fusion rules and relocation-aware trust weights.

Pure functions used by ``DecentralizedConsensusStrategy`` (sim/strategies.py).

Fusion engines (``engine``)
---------------------------
* ``"icf_ms"`` (default): information-weighted consensus on priors and
  measurements.  Priors are averaged in information form with (trust-weighted,
  renormalised) Metropolis weights; every accepted fresh sighting -- the robot's
  own and its neighbours' -- is added once:

      Y = sum_j a_j P_j^-1 + sum_s R_s^-1,   y = sum_j a_j P_j^-1 mu_j + sum_s R_s^-1 z_s

  Averaging can never count shared information twice, and each sighting is
  added once by every robot that hears it, so no sighting is ever counted more
  than once.  An isolated robot reduces to its own filter; on a fully connected
  network every robot averages the same priors and adds the same sightings.
  Does not need the team size.
* ``"icf"``: literal single-round ICF (Kamal et al. 2013): priors scaled by 1/N,
  sightings added, averaged, multiplied back by N.  With one round per step
  this counts a sighting up to N times (ablation, to show the overcounting).
* ``"ci"``: covariance intersection of the neighbours' posteriors (prior plus
  own sighting), no separate sighting exchange (ablation).

Trust weights (``weighting``)
-----------------------------
* ``"soft"`` (default): probability that an estimate still describes the
  target, given its disagreement with the reference and the time between their
  sightings (see ``trust_weight``).
* ``"hard"``: 1 if the chi-square gate passes, else 0.
* ``"none"``: always 1 (plain consensus, no relocation layer).

Neighbours' empty checks (``absence_update``)
--------------------------------------------
* ``"truncate"`` (default): negative information.  The target is not in the
  disk the neighbour saw empty, so the Gaussian is conditioned on "outside the
  disk" and moment-matched (``truncate_outside_disk``).  An estimate that
  barely overlaps the disk is left almost unchanged; one that sits inside it
  is pushed out of it and widened; one with almost no mass left is cleared.
* ``"clear"``: the old rule, forget the estimate whenever its mean lies in
  the disk (ablation).
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

ENGINES = ("icf_ms", "icf", "ci")
WEIGHTINGS = ("soft", "hard", "none")
ABSENCE_UPDATES = ("truncate", "clear")

# fixed standard-normal sample for the disk truncation (deterministic, so runs
# stay reproducible and paired)
_STD_NORMAL = np.random.default_rng(12345).standard_normal((4096, 2))

Gaussian = Tuple[np.ndarray, np.ndarray]   # (mean, cov)


def metropolis_weights(own_degree: int, neighbour_degrees: Dict[int, int]) -> Tuple[float, Dict[int, float]]:
    """Metropolis weights for one robot: w_ij = 1 / (1 + max(d_i, d_j)) for each
    neighbour j, and w_ii = 1 - sum_j w_ij.  Only local degrees are needed, and
    the weights stay well defined when the graph changes every step."""
    w = {j: 1.0 / (1.0 + max(own_degree, dj)) for j, dj in neighbour_degrees.items()}
    return 1.0 - sum(w.values()), w


def mahalanobis2(diff: np.ndarray, S: np.ndarray) -> float:
    return float(diff @ np.linalg.solve(S, diff))


def gaussian_density(diff: np.ndarray, S: np.ndarray) -> float:
    """N(diff; 0, S) for a 2D difference, per square metre."""
    return float(np.exp(-0.5 * mahalanobis2(diff, S)) / (2.0 * np.pi * np.sqrt(np.linalg.det(S))))


def trust_weight(cand: Gaussian, cand_seen: float, ref: Gaussian, ref_seen: float, *,
                 mode: str = "soft", mean_rest: float = 60.0, area: float = 1.0,
                 gate: float = 9.21) -> float:
    """How much to trust candidate estimate ``cand`` given the reference ``ref``
    (the estimate resting on the newest sighting).  Both must refer to the same
    time.

    soft:  pi = q N(d) / (q N(d) + (1 - q) / |A|),  q = exp(-(t_ref - t_cand) / T_rest)
           q is the prior probability that the target was not moved between the
           two sightings; a moved target lands uniformly on the reachable area A.
    hard:  1 if the chi-square gate passes, else 0.
    none:  1.
    """
    if mode == "none":
        return 1.0
    diff = np.asarray(cand[0], float) - np.asarray(ref[0], float)
    S = np.asarray(cand[1], float) + np.asarray(ref[1], float)
    if mode == "hard":
        return 1.0 if mahalanobis2(diff, S) <= gate else 0.0
    if mode != "soft":
        raise ValueError(f"unknown weighting {mode!r}; expected one of {WEIGHTINGS}")
    q = float(np.exp(-max(0.0, ref_seen - cand_seen) / mean_rest))
    if q >= 1.0:
        return 1.0
    like = q * gaussian_density(diff, S)
    return like / (like + (1.0 - q) / area)


def _info(mean: np.ndarray, cov: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    Y = np.linalg.inv(cov)
    return Y, Y @ mean


def _from_info(Y: np.ndarray, y: np.ndarray) -> Gaussian:
    P = np.linalg.inv(Y)
    P = 0.5 * (P + P.T)
    return P @ y, P


def fuse_priors_and_sightings(priors: Sequence[Tuple[float, np.ndarray, np.ndarray]],
                              sightings: Sequence[Tuple[float, np.ndarray, np.ndarray]],
                              sighting_scale: float = 1.0) -> Optional[Gaussian]:
    """Information-form fusion.

    priors     : (weight, mean, cov); the weights are renormalised to sum to 1
    sightings  : (weight, z, R); each contributes ``sighting_scale * weight * R^-1``
    Returns (mean, cov), or None if there is nothing to fuse."""
    Y, y = np.zeros((2, 2)), np.zeros(2)
    total = sum(w for w, _, _ in priors)
    if total > 0:
        for w, m, P in priors:
            Yi, yi = _info(m, P)
            Y += (w / total) * Yi
            y += (w / total) * yi
    for w, z, R in sightings:
        Ri = np.linalg.inv(R)
        Y += sighting_scale * w * Ri
        y += sighting_scale * w * (Ri @ z)
    if not np.any(Y):
        return None
    return _from_info(Y, y)


def covariance_intersection(estimates: Sequence[Tuple[float, np.ndarray, np.ndarray]]) -> Optional[Gaussian]:
    """Fast covariance intersection (weights proportional to weight / tr(P),
    Niehsen 2002): consistent whatever the correlation between estimates."""
    est = [(w / np.trace(P), m, P) for w, m, P in estimates if w > 0]
    total = sum(w for w, _, _ in est)
    if total <= 0:
        return None
    Y, y = np.zeros((2, 2)), np.zeros(2)
    for w, m, P in est:
        Yi, yi = _info(m, P)
        Y += (w / total) * Yi
        y += (w / total) * yi
    return _from_info(Y, y)


def kalman_combine(prior: Optional[Gaussian], sighting: Optional[Tuple[np.ndarray, np.ndarray]]) -> Optional[Gaussian]:
    """A prior plus one sighting in information form (either may be missing)."""
    Y, y = np.zeros((2, 2)), np.zeros(2)
    if prior is not None:
        Yi, yi = _info(*prior)
        Y += Yi
        y += yi
    if sighting is not None:
        z, R = sighting
        Ri = np.linalg.inv(R)
        Y += Ri
        y += Ri @ z
    if not np.any(Y):
        return None
    return _from_info(Y, y)


def truncate_outside_disk(mean: np.ndarray, cov: np.ndarray, centre: np.ndarray,
                          radius: float) -> Tuple[float, Optional[Gaussian]]:
    """Condition N(mean, cov) on the target lying *outside* the disk
    (``centre``, ``radius``) and moment-match a Gaussian to the result.

    Returns (survival, (mean, cov)): ``survival`` is the prior probability
    mass outside the disk; the Gaussian is None if no sample survives.
    Uses a fixed sample, so it is deterministic."""
    mean, cov = np.asarray(mean, float), np.asarray(cov, float)
    L = np.linalg.cholesky(0.5 * (cov + cov.T) + 1e-12 * np.eye(2))
    # explicit broadcasting: the BLAS matmul raises spurious FP warnings on macOS
    pts = mean + _STD_NORMAL[:, :1] * L[:, 0] + _STD_NORMAL[:, 1:] * L[:, 1]
    keep = np.linalg.norm(pts - np.asarray(centre, float), axis=1) > radius
    survival = float(keep.mean())
    if survival >= 1.0:
        return 1.0, (mean, cov)
    if not keep.any():
        return 0.0, None
    kept = pts[keep]
    m = kept.mean(axis=0)
    d = kept - m
    P = np.einsum("ni,nj->ij", d, d) / max(len(kept) - 1, 1)
    return survival, (m, 0.5 * (P + P.T))
