"""Decentralised hybrid consensus (sim/consensus.py, DecentralizedConsensusStrategy)."""
import numpy as np
import pytest

from sim import messages
from sim.consensus import (covariance_intersection, fuse_priors_and_sightings, metropolis_weights,
                           trust_weight)
from sim.environment import Environment
from sim.harness import SimConfig, Simulation
from sim.robot import Belief, Robot
from sim.strategies import DecentralizedConsensusStrategy, IndependentStrategy

SIGMA = 0.3
DT = 0.1
ENV = Environment()


# ---- pure functions -----------------------------------------------------------
def test_metropolis_weights_sum_to_one_and_use_the_larger_degree():
    w_self, w = metropolis_weights(2, {1: 1, 2: 3})
    assert w[1] == pytest.approx(1 / 3) and w[2] == pytest.approx(1 / 4)
    assert w_self + sum(w.values()) == pytest.approx(1.0)


def test_trust_weight_soft_hard_none():
    ref = (np.zeros(2), 0.1 * np.eye(2))
    near = (np.array([0.1, 0.0]), 0.1 * np.eye(2))
    far = (np.array([8.0, 0.0]), 0.1 * np.eye(2))
    kw = dict(mean_rest=60.0, area=200.0)
    assert trust_weight(near, 10.0, ref, 10.0, **kw) == 1.0           # same sighting time
    assert trust_weight(near, 5.0, ref, 10.0, **kw) > 0.99            # consistent, a bit older
    assert trust_weight(far, 5.0, ref, 10.0, **kw) < 1e-6             # old and far: target moved
    # the same distance is trusted less the older the estimate is
    mid = (np.array([1.5, 0.0]), 0.5 * np.eye(2))
    assert trust_weight(mid, 9.0, ref, 10.0, **kw) > trust_weight(mid, -50.0, ref, 10.0, **kw)
    assert trust_weight(far, 5.0, ref, 10.0, mode="hard", **kw) == 0.0
    assert trust_weight(near, 5.0, ref, 10.0, mode="hard", **kw) == 1.0
    assert trust_weight(far, 5.0, ref, 10.0, mode="none", **kw) == 1.0


def test_averaging_priors_never_adds_information():
    P = 0.2 * np.eye(2)
    m, C = fuse_priors_and_sightings([(0.5, np.zeros(2), P), (0.5, np.array([0.2, 0.0]), P)], [])
    np.testing.assert_allclose(C, P)                    # two copies of the same knowledge: no gain
    np.testing.assert_allclose(m, [0.1, 0.0])


def test_sightings_add_information_once_each():
    P, R = 0.2 * np.eye(2), SIGMA ** 2 * np.eye(2)
    _, C = fuse_priors_and_sightings([(1.0, np.zeros(2), P)], [(1.0, np.zeros(2), R)])
    np.testing.assert_allclose(np.linalg.inv(C), np.linalg.inv(P) + np.linalg.inv(R))


def test_covariance_intersection_is_never_more_certain_than_the_best_input():
    a = (1.0, np.zeros(2), np.diag([0.1, 1.0]))
    b = (1.0, np.zeros(2), np.diag([1.0, 0.1]))
    _, C = covariance_intersection([a, b])
    assert np.trace(C) >= 0.2 - 1e-9


# ---- a small hand-built network ---------------------------------------------------
class Net:
    """Robots on fixed positions with fixed links; messages arrive one step later."""

    def __init__(self, n, links, rng=0, **kw):
        kw.setdefault("defence", False)                # these tests are about fusion; the defence has its own
        self.robots = [Robot(i, np.array([2.0 * i, 0.0])) for i in range(n)]
        self.s = DecentralizedConsensusStrategy(**kw)
        self.s.reset(self.robots, np.random.default_rng(rng))
        self.s.bind(ENV)
        self.links = {i: set() for i in range(n)}
        for a, b in links:
            self.links[a].add(b)
            self.links[b].add(a)
        self.t = 0.0
        self.rng = np.random.default_rng(rng)
        self.events = []

    def step(self, sightings):
        """``sightings``: robot id -> true target position it sees this step."""
        for r in self.robots:
            z = sightings.get(r.id)
            z = None if z is None else np.asarray(z, float) + self.rng.normal(0, SIGMA, 2)
            msgs, r.inbox = r.inbox, []
            r.beliefs[0] = self.s.update_belief(r, 0, z, msgs, self.t)
            self.events += [(self.t, r.id, e) for e in self.s.extra_events(r, 0)]
        for r in self.robots:
            for _, payload in self.s.get_messages_to_send(r, None, self.robots, self.t):
                for j in self.links[r.id]:
                    self.robots[j].inbox.append(payload)
        self.t += DT

    def belief(self, i):
        return self.robots[i].beliefs.get(0, Belief())


def test_isolated_robot_matches_its_own_filter():
    """No neighbour information: exactly the independent strategy."""
    net = Net(1, [])
    ind = IndependentStrategy()
    r = Robot(0, np.zeros(2))
    ind.reset([r], np.random.default_rng(0))
    ind.bind(ENV)
    rng = np.random.default_rng(5)
    for k in range(60):
        z = np.array([3.0, 0.0]) + rng.normal(0, SIGMA, 2)
        net.robots[0].beliefs[0] = net.s.update_belief(net.robots[0], 0, z, [], k * DT)
        r.beliefs[0] = ind.update_belief(r, 0, z, [], k * DT)
    np.testing.assert_allclose(net.belief(0).mean, r.beliefs[0].mean)
    np.testing.assert_allclose(net.belief(0).cov, r.beliefs[0].cov)


def test_a_sighting_spreads_one_hop_per_step():
    net = Net(4, [(0, 1), (1, 2), (2, 3)])            # a line
    target = np.array([3.0, 10.0])                     # out of every robot's own view
    net.step({0: target})                              # robot 0 sees it once
    got = [net.belief(i).valid for i in range(4)]
    assert got == [True, False, False, False]
    for hop in (1, 2, 3):
        net.step({})
        assert net.belief(hop).valid and np.linalg.norm(net.belief(hop).mean - target) < 1.5
        assert all(not net.belief(i).valid for i in range(hop + 1, 4))


def test_no_robot_becomes_more_certain_than_all_sightings_together():
    """Robot 0 sees the target every step; robot 1 never does.  Neither may be
    more certain than a filter that had every sighting exactly once."""
    net = Net(2, [(0, 1)], model="static", process_noise=0.0)
    target = np.array([2.0, 10.0])
    n = 80
    for _ in range(n):
        net.step({0: target})
    best = SIGMA ** 2 / n                              # all n sightings fused once
    for i in range(2):
        assert net.belief(i).cov[0, 0] >= 0.95 * best


def test_literal_icf_overcounts_a_sparse_network():
    """The ablation: single-round ICF multiplies sightings by N, so with the
    same data it claims more certainty than the sightings justify."""
    target = np.array([2.0, 10.0])
    res = {}
    for engine in ("icf_ms", "icf"):
        net = Net(3, [(0, 1)], model="static", process_noise=0.0, engine=engine)
        for _ in range(30):
            net.step({0: target})
        res[engine] = net.belief(1).cov[0, 0]
    assert res["icf"] < res["icf_ms"]
    assert res["icf"] < SIGMA ** 2 / 30                 # more certain than all sightings together


def test_relocation_newer_information_wins_and_is_logged():
    """Robot 1 is confident about the old spot (static filter); robot 0 sees the
    target far away.  Robot 1 must drop its estimate rather than average it."""
    net = Net(2, [(0, 1)], model="static", process_noise=0.0)
    old, new = np.array([2.0, 10.0]), np.array([16.0, 10.0])
    for _ in range(30):
        net.step({0: old, 1: old})                     # both know the old position
    for _ in range(50):
        net.step({})                                   # 5 s unseen: the target is carried away
    for _ in range(3):
        net.step({0: new})                             # robot 0 finds it far away
    net.step({})
    assert np.linalg.norm(net.belief(1).mean - new) < 1.0
    assert any(i == 1 and e == "neighbour_reset" for _, i, e in net.events)


def test_without_the_relocation_layer_stale_estimates_pull_the_team_back():
    old, new = np.array([2.0, 10.0]), np.array([16.0, 10.0])
    final = {}
    for weighting in ("soft", "none"):
        net = Net(3, [(0, 1), (1, 2)], weighting=weighting, model="static", process_noise=0.0)
        for _ in range(50):
            net.step({1: old, 2: old})                 # robots 1 and 2 are sure it is at the old spot
        for _ in range(3):                             # robot 0 sees it somewhere else (3 in a row:
            net.step({0: new})                         # one far sighting is withheld as a possible outlier)
        net.step({})
        final[weighting] = np.linalg.norm(net.belief(1).mean - new)
    assert final["soft"] < 1.0
    assert final["none"] > 2.0 * final["soft"]


def test_neighbour_empty_check_clears_a_stale_estimate_but_not_a_newer_one():
    s = DecentralizedConsensusStrategy()
    r = Robot(0, np.array([10.0, 10.0]))
    s.reset([r], np.random.default_rng(0))
    s.bind(ENV)
    stale = Belief(mean=np.array([2.0, 2.0]), cov=0.1 * np.eye(2), timestamp=5.0, last_seen=5.0)
    checked = Belief(last_absence=8.0, absence_pos=np.array([2.0, 2.5]), absence_radius=2.4)
    a = messages.absence_message(1, 0, checked, 8.0)
    r.beliefs[0] = stale
    b = s.update_belief(r, 0, None, [a], 8.1)
    assert not b.valid and b.last_absence == 8.0 and "neighbour_absence" in s.extra_events(r, 0)
    newer = Belief(mean=np.array([2.0, 2.0]), cov=0.1 * np.eye(2), timestamp=9.0, last_seen=9.0)
    r.beliefs[0] = newer
    assert s.update_belief(r, 0, None, [a], 9.1).valid
    off = DecentralizedConsensusStrategy(share_absence=False)
    off.reset([r], np.random.default_rng(0))
    off.bind(ENV)
    r.beliefs[0] = stale
    assert off.update_belief(r, 0, None, [a], 8.1).valid


def test_a_single_far_sighting_is_not_shared_until_confirmed():
    """With the default of 3 outliers in a row, one far sighting is withheld
    locally and not broadcast, so it cannot reset the team on its own."""
    net = Net(2, [(0, 1)], model="static", process_noise=0.0)
    for _ in range(30):
        net.step({0: [2.0, 10.0], 1: [2.0, 10.0]})
    net.step({0: [16.0, 10.0]})
    net.step({})
    assert np.linalg.norm(net.belief(1).mean - [2.0, 10.0]) < 0.5


def test_messages_carry_prior_and_sighting_separately():
    net = Net(2, [(0, 1)])
    net.step({0: [3.0, 10.0]})                         # first sighting: no estimate before it
    msg = [m for m in net.robots[1].inbox if m.get("consensus")][0]
    assert msg["mean"] is None and msg["z"] is not None and msg["degree"] == 0
    net.step({0: [3.0, 10.0]})                         # robot 1 now has an estimate and sends it
    net.step({0: [3.0, 10.0]})
    msg = [m for m in net.robots[1].inbox if m.get("consensus") and m["sender"] == 0][0]
    assert msg["mean"] is not None and msg["z"] is not None and msg["degree"] == 1


def test_bad_options_rejected():
    for kw in ({"engine": "admm"}, {"weighting": "fuzzy"}, {"trust_floor": 1.5}):
        with pytest.raises(ValueError):
            DecentralizedConsensusStrategy(**kw)


# ---- full simulation ---------------------------------------------------------------
def run(seed, **kw):
    cfg = SimConfig(time_limit=120.0, query_interval=None, **kw)
    sim = Simulation(cfg, seed=seed)
    sim.run()
    return sim.summary()


def test_tiny_radio_range_reduces_to_the_independent_strategy():
    a = run(1, strategy="independent")
    b = run(1, strategy="decentralized", comm_range=0.01)
    assert a["rmse_mean"] == pytest.approx(b["rmse_mean"])


def test_sharing_beats_no_sharing():
    ind = np.mean([run(s, strategy="independent")["rmse_mean"] for s in range(3)])
    dec = np.mean([run(s, strategy="decentralized", comm_range=10.0)["rmse_mean"] for s in range(3)])
    assert dec < ind


@pytest.mark.parametrize("kw", [{"engine": "icf"}, {"engine": "ci"}, {"weighting": "hard"},
                                {"weighting": "none"}, {"share_absence": False}, {"model": "static"}])
def test_variants_run_under_loss_and_failures(kw):
    m = run(2, strategy="decentralized", strategy_kwargs=kw, packet_loss_prob=0.3, robot_failure_prob=0.5)
    assert np.isfinite(m["rmse_mean"])


# ---- neighbours' empty checks as negative information --------------------------
from sim.consensus import truncate_outside_disk  # noqa: E402


def test_truncation_matches_the_gaussian_mass_outside_the_disk():
    surv, (m, P) = truncate_outside_disk(np.zeros(2), np.eye(2), np.zeros(2), 1.0)
    assert surv == pytest.approx(np.exp(-0.5), abs=0.02)        # chi-square(2) tail
    assert np.allclose(m, 0.0, atol=0.05) and np.trace(P) > 2.0  # symmetric: wider, same centre
    surv, (m, _) = truncate_outside_disk(np.array([1.0, 0.0]), np.eye(2), np.zeros(2), 1.0)
    assert m[0] > 1.0                                            # pushed away from the empty disk
    surv, (m, P) = truncate_outside_disk(np.array([10.0, 0.0]), np.eye(2), np.zeros(2), 1.0)
    assert surv == 1.0 and np.allclose(m, [10.0, 0.0])           # no overlap: unchanged
    assert truncate_outside_disk(np.zeros(2), 0.01 * np.eye(2), np.zeros(2), 1.0)[1] is None


def _absence_setup(**kw):
    s = DecentralizedConsensusStrategy(**kw)
    r = Robot(0, np.array([10.0, 10.0]))
    s.reset([r], np.random.default_rng(0))
    s.bind(ENV)
    return s, r


def test_uncertain_estimate_is_narrowed_not_cleared_and_each_check_used_once():
    s, r = _absence_setup()
    wide = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=5.0, last_seen=5.0)
    checked = Belief(last_absence=8.0, absence_pos=np.array([2.0, 1.0]), absence_radius=1.5)
    a = messages.absence_message(1, 0, checked, 8.0)
    r.beliefs[0] = wide
    b = s.update_belief(r, 0, None, [a], 8.1)
    assert b.valid and "neighbour_absence_truncate" in s.extra_events(r, 0)
    assert b.mean[1] > 2.15                              # moved away from the empty disk
    r.beliefs[0] = b
    b2 = s.update_belief(r, 0, None, [a], 8.2)           # the same check again: not reapplied
    assert "neighbour_absence_truncate" not in s.extra_events(r, 0)
    assert np.linalg.norm(b2.mean - b.mean) < 0.05


def test_clear_mode_forgets_an_uncertain_estimate_in_the_disk():
    s, r = _absence_setup(absence_update="clear")
    r.beliefs[0] = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=5.0, last_seen=5.0)
    checked = Belief(last_absence=8.0, absence_pos=np.array([2.0, 1.0]), absence_radius=1.5)
    b = s.update_belief(r, 0, None, [messages.absence_message(1, 0, checked, 8.0)], 8.1)
    assert not b.valid
    with pytest.raises(ValueError):
        DecentralizedConsensusStrategy(absence_update="bogus")


def test_mixture_rule_clears_an_old_estimate_but_narrows_a_recent_one():
    # same overlap with the empty disk; only the age of the last sighting differs
    checked = Belief(last_absence=100.0, absence_pos=np.array([2.0, 1.0]), absence_radius=1.5)
    a = messages.absence_message(1, 0, checked, 100.0)
    s, r = _absence_setup()
    r.beliefs[0] = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=99.0, last_seen=99.0)
    assert s.update_belief(r, 0, None, [a], 100.1).valid                 # seen 1 s ago: probably still near
    s, r = _absence_setup()
    r.beliefs[0] = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=99.0, last_seen=0.0,
                                p_stay=float(np.exp(-100.0 / 60.0)))   # unseen for 100 s
    assert not s.update_belief(r, 0, None, [a], 100.1).valid             # seen 100 s ago: likely moved
    s, r = _absence_setup(absence_keep="mass")
    r.beliefs[0] = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=99.0, last_seen=0.0,
                                p_stay=float(np.exp(-100.0 / 60.0)))   # unseen for 100 s
    assert s.update_belief(r, 0, None, [a], 100.1).valid                 # mass rule ignores age


# ---- centralised with the same empty-check rule, broadcast period, KCF ---------
from sim.strategies import CentralizedStrategy, KCFStrategy  # noqa: E402


def test_centralised_truncate_narrows_where_the_old_rule_clears():
    checked = Belief(last_absence=8.0, absence_pos=np.array([2.0, 1.0]), absence_radius=1.5)
    a = messages.absence_message(99, 0, checked, 8.0)
    belief = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=7.0, last_seen=7.0)
    out = {}
    for mode in ("clear", "truncate"):
        s = CentralizedStrategy(absence_update=mode)
        s.reset([Robot(0, np.array([10.0, 10.0]))], np.random.default_rng(0))
        s.bind(ENV)
        out[mode] = s._receive_absence(belief, a)
    assert not out["clear"].valid
    assert out["truncate"].valid and out["truncate"].mean[1] > 2.1      # pushed out of the disk
    s = CentralizedStrategy(absence_update="truncate")
    s.reset([Robot(0, np.array([10.0, 10.0]))], np.random.default_rng(0))
    s.bind(ENV)
    again = s._receive_absence(out["truncate"], a)                      # the same check twice: no change
    np.testing.assert_allclose(again.mean, out["truncate"].mean)
    old = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=0.0, last_seen=0.0,
                 p_stay=float(np.exp(-100.0 / 60.0)))
    late = Belief(last_absence=100.0, absence_pos=np.array([2.0, 1.0]), absence_radius=1.5)
    assert not s._receive_absence(old, messages.absence_message(99, 0, late, 100.0)).valid      # seen long ago: likely moved


def test_broadcast_period_sends_sightings_at_once_and_estimates_on_schedule():
    net = Net(2, [(0, 1)], broadcast_period=1.0)
    sent = []
    for k in range(30):
        net.step({0: np.array([1.0, 8.0])} if k < 3 else {})
        sent.append(net.s._last_prior_sent.get((0, 0), None))
    s = Net(2, [(0, 1)])
    r = s.robots[0]
    s.step({0: np.array([1.0, 8.0])})
    # sightings always go out, even between estimate broadcasts
    assert s.s.get_messages_to_send(r, None, s.robots, 0.0)
    slow = Net(1, [], broadcast_period=1.0)
    slow.step({0: np.array([1.0, 8.0])})
    n = 0
    for k in range(20):
        slow.step({})
        n += len(slow.s.get_messages_to_send(slow.robots[0], None, slow.robots, slow.t))
    assert n <= 3                                                       # about one per second of 2 s (DT-dependent)
    with pytest.raises(ValueError):
        DecentralizedConsensusStrategy(broadcast_period=-1.0)


def test_kcf_isolated_robot_equals_independent_and_neighbour_sighting_helps():
    k = KCFStrategy()
    ind = IndependentStrategy()
    ra, rb = Robot(0, np.zeros(2)), Robot(0, np.zeros(2))
    for st, r in ((k, ra), (ind, rb)):
        st.reset([r], np.random.default_rng(0))
        st.bind(ENV)
    rng = np.random.default_rng(5)
    for i in range(40):
        z = np.array([3.0, 0.0]) + rng.normal(0, SIGMA, 2)
        ra.beliefs[0] = k.update_belief(ra, 0, z, [], i * DT)
        rb.beliefs[0] = ind.update_belief(rb, 0, z, [], i * DT)
    np.testing.assert_allclose(ra.beliefs[0].mean, rb.beliefs[0].mean)
    # a neighbour's sighting reaches a robot that has seen nothing
    r2 = Robot(1, np.array([2.0, 0.0]))
    k.reset([r2], np.random.default_rng(0))
    k.bind(ENV)
    msg = messages.consensus_message(0, 0, None, (np.array([3.0, 8.0]), SIGMA ** 2 * np.eye(2), 0.0), 1, 0.0)
    b = k.update_belief(r2, 0, None, [msg], 0.1)
    assert b.valid and np.linalg.norm(b.mean - [3.0, 8.0]) < 0.5


def test_a_neighbour_tracks_a_carried_target_better_with_velocity_handling():
    """Robot 0 watches a target carried at 1.2 m/s, robot 1 only hears about it.
    Advancing the neighbour's sightings and keeping the velocity-position
    correlation leave robot 1 with a smaller lag than the position-only fusion."""
    def lag(**kw):
        errs = []
        for seed in range(6):
            net = Net(2, [(0, 1)], rng=seed, **kw)
            for k in range(80):
                truth = np.array([3.0, 3.0]) + np.array([1.2, 0.0]) * k * DT
                net.step({0: truth})
                if k >= 40:
                    errs.append(np.linalg.norm(net.belief(1).mean - truth))
        return float(np.mean(errs))
    assert lag() < lag(advance_sightings=False, share_velocity=False, keep_velocity_correlation=False)


# ---- the estimate as a mixture: probability the target has not been moved -------------
def test_p_stay_decays_with_time_and_a_sighting_restores_it():
    from sim.estimator import Estimator, EstimatorConfig
    est = Estimator(EstimatorConfig())
    b = est.update(0, 0, Belief(), np.array([5.0, 5.0]), 0.1, 0.0)
    assert b.p_stay == 1.0
    later = est.predict(b, 30.0)
    assert later.p_stay == pytest.approx(np.exp(-30.0 / est.config.mean_rest))
    again = est.update(0, 0, later, np.array([5.0, 5.0]), 0.1, 30.0)
    assert again.p_stay == 1.0


def test_neighbours_empty_check_lowers_p_stay_and_a_fresh_sighting_pins_it():
    checked = Belief(last_absence=100.0, absence_pos=np.array([2.0, 1.0]), absence_radius=1.5)
    a = messages.absence_message(1, 0, checked, 100.0)
    s, r = _absence_setup()
    r.beliefs[0] = Belief(mean=np.array([2.0, 2.0]), cov=4.0 * np.eye(2), timestamp=99.0, last_seen=99.0,
                          p_stay=0.9)
    out = s.update_belief(r, 0, None, [a], 100.1)
    assert out.valid and out.p_stay < 0.9 * np.exp(-0.2 / 60.0)      # the check counts against "still here"
    net = Net(2, [(0, 1)])
    for k in range(30):
        net.step({0: [3.0, 3.0]})
    assert net.belief(1).p_stay == pytest.approx(1.0)                # neighbour's sightings keep it pinned
    for k in range(20):
        net.step({})
    assert net.belief(1).p_stay < 1.0 and net.belief(0).p_stay < 1.0


def test_mixture_calibration_is_zero_gap_when_hits_match_predictions():
    import pandas as pd
    from sim.metrics import mixture_calibration
    rng = np.random.default_rng(0)
    pred = rng.uniform(0.5, 0.95, 20000)
    nees = np.where(rng.uniform(size=pred.size) < pred, 1.0, 50.0)
    out = mixture_calibration(pd.DataFrame({"nees": nees, "cover_pred": pred, "logscore": -1.0}))
    assert out["mix_ece"] < 0.02 and abs(out["mix_cov_obs"] - out["mix_cov_pred"]) < 0.01


# ---- gating metrics and the compromised-robot extension ----------------------------------
def test_gating_metrics_count_false_resets_and_missed_relocations():
    import pandas as pd  # noqa: F401
    from sim.metrics import gating_metrics
    log = [
        # belief right: one noisy sighting flagged as an outlier and reset, one accepted
        dict(prior_error=0.2, prior_std=0.3, outlier=True, reset=True),
        dict(prior_error=0.3, prior_std=0.3, outlier=False, reset=False),
        # belief confidently wrong (target moved): one caught, one smoothed away
        dict(prior_error=5.0, prior_std=0.3, outlier=True, reset=True),
        dict(prior_error=5.0, prior_std=0.3, outlier=False, reset=False),
        # belief wrong but unsure: not counted as a miss
        dict(prior_error=5.0, prior_std=3.0, outlier=False, reset=False),
    ]
    out = gating_metrics(log)
    assert out["gate_false_reset_rate"] == pytest.approx(0.5)
    assert out["gate_missed_rate"] == pytest.approx(0.5)
    assert out["gate_decisions"] == 5


def test_a_spoofer_reports_a_fabricated_position_and_is_not_scored():
    cfg = SimConfig.from_file("sim/configs/default.yaml").with_overrides(
        strategy="independent", n_robots=3, n_spoofers=1, spoof_start=0.0, time_limit=20.0,
        query_interval=None, query_times=[])
    sim = Simulation(cfg, seed=1, env=ENV if False else None)
    sim.run()
    df = sim.step_dataframe()
    assert df[df.robot_id == 2].error_eval.isna().all()             # the compromised robot is not scored
    assert df[df.robot_id != 2].error_eval.notna().any()
    fake = sim._fake[0]
    spoofer_belief = df[(df.robot_id == 2) & (df.t > 5)][["belief_x", "belief_y"]].dropna().to_numpy()
    assert np.linalg.norm(spoofer_belief.mean(axis=0) - fake) < 1.0   # it believes its own lie


def _defence_setup(**kw):
    net = Net(2, [(0, 1)], defence=True, **kw)
    return net


def test_defence_ignores_a_sighting_nobody_could_have_made_and_a_teleporting_target():
    net = _defence_setup()
    for _ in range(40):
        net.step({0: [3.0, 3.0], 1: [3.0, 3.0]})
    base = net.belief(1).mean.copy()
    # robot 0 now claims the target is 20 m away (out of any sensor's reach from robot 1) at once
    for _ in range(8):
        net.step({0: [3.0 + 20.0, 3.0]})
    assert np.linalg.norm(net.belief(1).mean - base) < 1.0
    # and a claim within reach but impossibly far for the time since the last confirmation
    net2 = _defence_setup()
    for _ in range(40):
        net2.step({0: [3.0, 3.0], 1: [3.0, 3.0]})
    base2 = net2.belief(1).mean.copy()
    for _ in range(8):
        net2.step({0: [3.0 + 8.0, 3.0]})
    assert np.linalg.norm(net2.belief(1).mean - base2) < 1.0
    # without the defence the same claim drags the neighbour away
    net3 = Net(2, [(0, 1)], defence=False)
    for _ in range(40):
        net3.step({0: [3.0, 3.0], 1: [3.0, 3.0]})
    for _ in range(8):
        net3.step({0: [3.0 + 8.0, 3.0]})
    assert np.linalg.norm(net3.belief(1).mean - base2) > 2.0


def test_defence_accepts_a_genuine_relocation_after_a_long_rest():
    net = _defence_setup()
    for _ in range(20):
        net.step({0: [3.0, 3.0]})
    for _ in range(400):                      # 40 s of nobody seeing it: it could have gone anywhere
        net.step({})
    for _ in range(10):
        net.step({0: [3.0 + 5.0, 3.0]})
    assert np.linalg.norm(net.belief(1).mean - np.array([8.0, 3.0])) < 1.5


def test_defence_is_on_by_default_and_unknown_options_are_rejected():
    assert DecentralizedConsensusStrategy().defence is True
    assert DecentralizedConsensusStrategy(defence=False).defence is False
    with pytest.raises(ValueError, match="defence"):
        IndependentStrategy(defence=True)
    with pytest.raises(ValueError, match="no option"):
        DecentralizedConsensusStrategy(gate_probb=0.9)
