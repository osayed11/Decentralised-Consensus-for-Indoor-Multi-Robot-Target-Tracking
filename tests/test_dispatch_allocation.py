"""Hungarian (centralized) and flooded-auction (decentralized) dispatch."""
import networkx as nx
import numpy as np
import pytest

from sim.dispatch_allocation import auction_allocate, hungarian_allocate, resolve_mode
from sim.harness import SimConfig, Simulation
from sim.robot import Belief, Robot
from sim.target import Target

def _env():
    from sim.environment import Environment
    return Environment.from_size(20.0, 20.0)       # empty room: route length is the straight line


def _belief(x, y):
    return Belief(mean=np.array([x, y], float), cov=0.1 * np.eye(2), timestamp=0.0, source="fused")


class _T:                       # a target stand-in: only the id is read
    def __init__(self, i):
        self.id = i


def _robots(positions):
    return [Robot(i, np.array(p, float)) for i, p in enumerate(positions)]


def test_mode_resolution():
    assert resolve_mode("strategy", "centralized") == "hungarian"
    assert resolve_mode("strategy", "decentralized") == "search"
    assert resolve_mode("strategy", "independent") == "global"
    assert resolve_mode("auction", "centralized") == "auction"
    with pytest.raises(ValueError):
        resolve_mode("bogus", "x")


def test_hungarian_beats_greedy_on_a_crossing_case():
    env = _env()
    # two robots, two targets laid out so that the greedy choice for target 0 ruins target 1
    r = _robots([(2.0, 2.0), (4.0, 2.0)])
    hub = {0: _belief(3.0, 2.0), 1: _belief(8.0, 2.0)}
    out = hungarian_allocate([_T(0), _T(1)], r, set(), hub, True, env)
    assert out[0][0] == 0 and out[1][0] == 1                      # total 1 + 4 = 5 against greedy 1 + 6 = 7
    assert out[0][1] is hub[0] and out[0][2] == "hungarian"


def test_hungarian_needs_the_server_and_skips_busy_robots():
    env = _env()
    r = _robots([(2.0, 2.0), (4.0, 2.0)])
    hub = {0: _belief(3.0, 2.0)}
    down = hungarian_allocate([_T(0)], r, set(), hub, False, env)
    assert down[0][0] is None and down[0][2] == "coordinator_down"
    busy = hungarian_allocate([_T(0)], r, {0}, hub, True, env)
    assert busy[0][0] == 1


def test_auction_is_limited_by_the_network():
    env = _env()
    r = _robots([(2.0, 2.0), (4.0, 2.0), (6.0, 2.0)])
    for k, rob in enumerate(r):
        rob.beliefs[0] = _belief(2.5 + 0.0 * k, 2.0)
    g = nx.Graph(); g.add_nodes_from([0, 1, 2]); g.add_edges_from([(0, 1), (1, 2)])
    for seed in range(40):
        out = auction_allocate([_T(0)], r, set(), g, 0.0, None, np.random.default_rng(seed), env)
        assert out[0][0] == 0                                    # everyone is reachable: the nearest wins
    g2 = nx.Graph(); g2.add_nodes_from([0, 1, 2])                # no links: only the entry robot can answer
    winners = {auction_allocate([_T(0)], r, set(), g2, 0.0, None, np.random.default_rng(s), env)[0][0]
               for s in range(60)}
    assert winners == {0, 1, 2}
    one_hop = {auction_allocate([_T(0)], r, set(), g, 0.0, 1, np.random.default_rng(s), env)[0][0]
               for s in range(60)}
    assert 0 in one_hop and len(one_hop) >= 1


def test_total_loss_leaves_only_the_entry_robot():
    env = _env()
    r = _robots([(2.0, 2.0), (4.0, 2.0)])
    for rob in r:
        rob.beliefs[0] = _belief(3.0, 2.0)
    g = nx.Graph(); g.add_nodes_from([0, 1]); g.add_edge(0, 1)
    out = auction_allocate([_T(0)], r, set(), g, 1.0, None, np.random.default_rng(0), env)
    assert out[0][3] == 1                                         # one bidder


def _run(mode, strategy, **kw):
    cfg = SimConfig.from_file("sim/configs/dispatch_pilot.yaml").with_overrides(
        strategy=strategy, dispatch_mode=mode, n_robots=4, query_times=[60.0], time_limit=90.0, seed=2, **kw)
    sim = Simulation(cfg)
    sim.run()
    return sim


def test_default_mode_is_unchanged_and_new_modes_run_end_to_end():
    base = _run("global", "decentralized")
    assert base.dispatcher.results[0].n_bidders == 0
    for mode, strategy in (("hungarian", "centralized"), ("auction", "decentralized"), ("strategy", "decentralized")):
        sim = _run(mode, strategy)
        res = sim.dispatcher.results
        assert len(res) == 1 and res[0].reason != "" and res[0].n_bidders >= 0


def test_centralised_dispatch_stops_when_the_server_is_down():
    sim = _run("hungarian", "centralized", coordinator_failure_time=10.0)
    assert sim.dispatcher.results[0].reason == "coordinator_down"
    ok = _run("global", "centralized", coordinator_failure_time=10.0)
    assert ok.dispatcher.results[0].reason != "coordinator_down"
