"""Basic checks.  Run:  python -m pytest -q      (or)  python tests/test_planners.py"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from route_finder.planners import AStarPlanner, DStarLitePlanner, RRTStarPlanner  # noqa: E402
from route_finder.planners.common import path_cost  # noqa: E402
from route_finder.world import REGIMES, generate  # noqa: E402


def test_dstar_matches_astar_cost():
    for regime in REGIMES:
        for seed in (1, 2, 3):
            w = generate(regime, seed)
            R = w.risk(0)
            for rho in (0.0, 1.0, 3.0):
                a = AStarPlanner(rho); a.reset(R, w.blocked, w.start, w.goal)
                d = DStarLitePlanner(rho); d.reset(R, w.blocked, w.start, w.goal)
                pa, pd = a.plan(w.start), d.plan(w.start)
                assert pa and pd
                ca, cd = path_cost(pa, R, w.blocked, rho), path_cost(pd, R, w.blocked, rho)
                assert abs(ca - cd) / ca < 0.03, (regime, seed, rho, ca, cd)


def test_dstar_repair_equals_fresh_plan():
    w = generate("spreading_fire", 4)
    rho = 2.0
    R0 = w.risk(0)
    d = DStarLitePlanner(rho); d.reset(R0, w.blocked, w.start, w.goal)
    path = d.plan(w.start)
    cur = path[len(path) // 3]
    R1 = w.risk(40)
    d.on_changes(R1, np.argwhere(np.abs(R1 - R0) > 0.005))
    repaired = d.plan(cur)
    a = AStarPlanner(rho); a.reset(R1, w.blocked, cur, w.goal)
    fresh = a.plan(cur)
    c1, c2 = path_cost(repaired, R1, w.blocked, rho), path_cost(fresh, R1, w.blocked, rho)
    assert abs(c1 - c2) / c2 < 0.03, (c1, c2)


def test_risk_aware_avoids_fire():
    w = generate("static_clutter", 1)
    R = w.risk(0)
    d = DStarLitePlanner(3.0); d.reset(R, w.blocked, w.start, w.goal)
    p = d.plan(w.start)
    assert max(R[c] for c in p) < 0.95


def test_rrtstar_finds_route():
    w = generate("static_clutter", 2)
    R = w.risk(0)
    r = RRTStarPlanner(1.0, seed=2); r.reset(R, w.blocked, w.start, w.goal)
    assert r.plan(w.start) is not None


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
