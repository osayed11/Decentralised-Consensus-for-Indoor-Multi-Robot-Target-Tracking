"""Query-time cooperative search (sim/dispatch_search.py)."""
import numpy as np

from sim.dispatch_search import MAP, SearchDispatcher, SearchOptions
from sim.environment import Environment
from sim.harness import SimConfig, Simulation
from sim.robot import Belief, Robot
from sim.target import Target


def _setup(n=3, **opts):
    env = Environment.from_size(10.0, 10.0)
    robots = [Robot(i, np.array([1.0 + 3.0 * i, 1.0])) for i in range(n)]
    targets = [Target(0, np.array([8.0, 8.0]))]
    d = SearchDispatcher(env, options=SearchOptions(**opts), mean_rest=60.0)
    d.bind(robots, targets)
    return d, robots, targets


def test_cleared_maps_merge_to_the_same_state_in_any_order_with_duplicates_and_losses():
    d, robots, _ = _setup()
    n = len(d._centres)
    rng = np.random.default_rng(0)
    parts = [np.where(rng.random(n) < 0.3, rng.uniform(0, 50, n), -np.inf) for _ in range(3)]
    expected = np.max(parts, axis=0)
    msgs = [{"type": MAP, "target_id": 0, "cleared": p} for p in parts]
    d.on_sense(robots[1], {0: None}, msgs[::-1] + msgs[:1], 0.0)        # reversed, one duplicated
    d.on_sense(robots[2], {0: None}, msgs[:2], 0.0)                     # one lost ...
    d.on_sense(robots[2], {0: None}, msgs[2:] + msgs[:1], 1.0)          # ... arrives later
    a, b = d._cleared[(1, 0)].copy(), d._cleared[(2, 0)].copy()
    far = np.linalg.norm(d._centres - robots[1].position, axis=1) > 3.0
    far &= np.linalg.norm(d._centres - robots[2].position, axis=1) > 3.0   # away from their own sensing
    np.testing.assert_array_equal(a[far], expected[far])
    np.testing.assert_array_equal(b[far], expected[far])


def test_search_weights_follow_the_belief_and_drop_cells_seen_empty_after_the_query():
    d, robots, _ = _setup()
    r = robots[0]
    r.beliefs[0] = Belief(mean=np.array([7.0, 7.0]), cov=0.2 * np.eye(2), timestamp=50.0, last_seen=50.0, p_stay=0.9)
    w = d.weights(r, 0, t_query=100.0)
    peak = np.argmax(w)
    assert np.linalg.norm(d._centres[peak] - [7.0, 7.0]) < 0.5
    assert abs(w.sum() - 1.0) < 1e-9
    d._cleared[(0, 0)][peak] = 101.0                                  # seen empty after the query
    assert d.weights(r, 0, t_query=100.0)[peak] == 0.0
    # with no belief every cell not checked recently is equally likely
    r.beliefs[0] = Belief()
    d._cleared[(0, 0)][:] = -np.inf
    d._cleared[(0, 0)][:5] = 99.0                                     # checked just before the query
    w = d.weights(r, 0, t_query=100.0)
    assert w[0] < w[10] and np.allclose(w[10:], w[10])


def _sim(mode, seed=0, **opts):
    cfg = SimConfig.from_file("sim/configs/dispatch_pilot.yaml").with_overrides(
        strategy="decentralized", dispatch_mode=mode, n_robots=4, query_times=[100.0],
        time_limit=165.0, seed=seed, search_options=opts)
    sim = Simulation(cfg)
    sim.run()
    return sim.dispatcher.results[0]


def test_search_finds_a_target_that_ordinary_dispatch_misses():
    assert _sim("global").reason == "target_not_at_belief"
    found = _sim("search")
    assert found.success and found.reason == "reached_target" and found.n_bidders >= 2


def test_solo_ablation_keeps_the_search_to_the_entry_robot():
    res = _sim("search", helpers=False, share_maps=False, claims=False)
    assert res.n_bidders == 1
