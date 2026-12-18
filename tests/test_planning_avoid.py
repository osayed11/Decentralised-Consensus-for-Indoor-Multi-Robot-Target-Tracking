"""Planning around crashed robots (static obstacles not in the map)."""
import numpy as np

from sim.environment import Environment
from sim.planning import plan_path


def _min_clearance(start, path, point):
    pts = [np.asarray(start, float)] + path
    d = []
    for a, b in zip(pts[:-1], pts[1:]):
        for s in np.linspace(0.0, 1.0, 50):
            d.append(np.linalg.norm(a + s * (b - a) - point))
    return min(d)


def test_path_goes_round_an_avoided_point_and_keeps_its_margin():
    env = Environment.from_size(10.0, 10.0)
    start, goal, crashed = np.array([2.0, 5.0]), np.array([8.0, 5.0]), np.array([5.0, 5.0])
    straight = plan_path(start, goal, env)
    assert _min_clearance(start, straight, crashed) < 0.1          # the plain path runs through it
    around = plan_path(start, goal, env, avoid=[crashed], avoid_radius=0.9)
    assert around and np.allclose(around[-1], goal)
    assert _min_clearance(start, around, crashed) >= 0.9 - env.resolution


def test_a_robot_inside_the_margin_can_still_leave():
    env = Environment.from_size(10.0, 10.0)
    start, crashed = np.array([5.5, 5.0]), np.array([5.0, 5.0])
    assert plan_path(start, np.array([8.0, 8.0]), env, avoid=[crashed], avoid_radius=0.9)
