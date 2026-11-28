"""A* (Hart, Nilsson & Raphael, 1968) on the risk-weighted grid.

With rho = 0 this is the risk-blind baseline: it only avoids impassable cells and happily
flies through fire.  With rho > 0 it finds the same optimal route as D* Lite, but it has to
search again from scratch every time the map changes.
"""
from __future__ import annotations

import heapq
import math

from .common import INF, MOVES, octile


class AStarPlanner:
    name = "A*"

    def __init__(self, rho: float):
        self.rho = rho
        self.R = None
        self.blocked = None
        self.goal = None

    def reset(self, R, blocked, start, goal):
        self.R, self.blocked, self.goal = R, blocked, goal

    def on_changes(self, R, changed_cells):
        self.R = R  # A* just uses the newest map next time it plans

    def plan(self, start):
        R, blocked, goal, rho = self.R, self.blocked, self.goal, self.rho
        n = R.shape[0]
        start = tuple(start)
        g = {start: 0.0}
        parent = {start: None}
        heap = [(octile(start, goal), 0.0, start)]
        closed = set()
        while heap:
            f, gs, s = heapq.heappop(heap)
            if s in closed:
                continue
            if s == goal:
                break
            closed.add(s)
            for dr, dc, L in MOVES:
                v = (s[0] + dr, s[1] + dc)
                if not (0 <= v[0] < n and 0 <= v[1] < n) or blocked[v]:
                    continue
                if dr and dc and (blocked[s[0] + dr, s[1]] or blocked[s[0], s[1] + dc]):
                    continue  # no corner cutting past a building
                ng = gs + L * math.exp(rho * R[v])
                if ng < g.get(v, INF):
                    g[v] = ng
                    parent[v] = s
                    heapq.heappush(heap, (ng + octile(v, goal), ng, v))
        if goal not in parent:
            return None
        path, s = [], goal
        while s is not None:
            path.append(s)
            s = parent[s]
        return path[::-1]
