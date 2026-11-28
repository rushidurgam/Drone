"""RRT* (Karaman & Frazzoli, 2011) - the sampling-based baseline.

Grows a tree of random points in continuous space, always connecting new points through the
cheapest parent and "rewiring" neighbours.  Edge cost uses the same risk weighting
(length x e^(rho * R)) integrated along the edge.  It has no memory between plans, so after
every map change it plans again from scratch.
"""
from __future__ import annotations

import math

import numpy as np

from .common import INF, segment_cost


class RRTStarPlanner:
    name = "RRT*"

    def __init__(self, rho: float, iterations: int = 700, step: float = 4.0, radius: float = 6.0, seed: int = 0):
        self.rho = rho
        self.iterations = iterations
        self.step = step
        self.radius = radius
        self.rng = np.random.default_rng(seed)

    def reset(self, R, blocked, start, goal):
        self.R, self.blocked, self.goal = R, blocked, tuple(map(float, goal))

    def on_changes(self, R, changed_cells):
        self.R = R

    def plan(self, start):
        R, blocked, rho, goal = self.R, self.blocked, self.rho, self.goal
        n = R.shape[0]
        start = tuple(map(float, start))
        pts = np.zeros((self.iterations + 2, 2))
        cost = np.full(self.iterations + 2, INF)
        parent = np.full(self.iterations + 2, -1, dtype=int)
        pts[0] = start
        cost[0] = 0.0
        count = 1
        best_goal, best_goal_cost = -1, INF
        for _ in range(self.iterations):
            if self.rng.random() < 0.1:
                q = np.array(goal)
            else:
                q = self.rng.uniform(0, n - 1, size=2)
            d = np.hypot(*(pts[:count] - q).T)
            near_i = int(np.argmin(d))
            p = pts[near_i]
            dist = d[near_i]
            if dist < 1e-6:
                continue
            new = p + (q - p) * min(1.0, self.step / dist)
            rc = (int(round(new[0])), int(round(new[1])))
            if blocked[rc]:
                continue
            dn = np.hypot(*(pts[:count] - new).T)
            neigh = np.nonzero(dn <= self.radius)[0]
            best_c, best_p = INF, -1
            edge_costs = {}
            for j in neigh:
                c_edge = segment_cost(tuple(pts[j]), tuple(new), R, blocked, rho, step=0.5)
                edge_costs[j] = c_edge
                if cost[j] + c_edge < best_c:
                    best_c, best_p = cost[j] + c_edge, j
            if best_p < 0:
                continue
            k = count
            pts[k], cost[k], parent[k] = new, best_c, best_p
            count += 1
            # rewire
            for j in neigh:
                c_edge = edge_costs[j]
                if best_c + c_edge < cost[j]:
                    cost[j] = best_c + c_edge
                    parent[j] = k
            # try to connect to goal
            if math.dist(tuple(new), goal) <= self.step:
                c_goal = segment_cost(tuple(new), goal, R, blocked, rho, step=0.5)
                if best_c + c_goal < best_goal_cost:
                    best_goal_cost = best_c + c_goal
                    best_goal = k
        if best_goal < 0:
            return None
        path = [goal]
        i = best_goal
        while i >= 0:
            path.append(tuple(pts[i]))
            i = parent[i]
        return path[::-1]
