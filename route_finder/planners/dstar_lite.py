"""Risk-Weighted D* Lite - the core planner of this project.

D* Lite (Koenig & Likhachev, 2002) searches BACKWARDS from the goal and keeps its search
results.  When some cells change (fire spreads, a new hazard appears) it updates only those
cells and whatever depends on them, then repairs the route from the drone's current position
instead of planning from scratch.

Risk weighting (this project's design choice): moving into cell x costs
    step length x e^(rho * R(x))
so risky cells are "more expensive" and the route bends around them.

Implementation notes: cells are stored as flat indices (row * n + col) in plain Python lists
for speed; neighbour lists are precomputed once because buildings / no-fly zones do not move.
"""
from __future__ import annotations

import heapq
import math

import numpy as np

INF = float("inf")
SQRT2 = math.sqrt(2.0)


class DStarLitePlanner:
    name = "Risk-Weighted D* Lite"

    def __init__(self, rho: float):
        self.rho = rho

    # ---------- public API (same as the other planners) ----------
    def reset(self, R, blocked, start, goal):
        n = R.shape[0]
        self.n = n
        N = n * n
        self.blocked = blocked
        blk = blocked.ravel().tolist()
        self.rows = [i // n for i in range(N)]
        self.cols = [i % n for i in range(N)]
        # neighbour lists (both directions are symmetric): (index, length)
        nb = [[] for _ in range(N)]
        for r in range(n):
            for c in range(n):
                u = r * n + c
                if blk[u]:
                    continue
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        if dr == 0 and dc == 0:
                            continue
                        rr, cc = r + dr, c + dc
                        if not (0 <= rr < n and 0 <= cc < n):
                            continue
                        v = rr * n + cc
                        if blk[v]:
                            continue
                        if dr and dc and (blk[rr * n + c] or blk[r * n + cc]):
                            continue  # no corner cutting past a building
                        nb[u].append((v, SQRT2 if (dr and dc) else 1.0))
        self.nb = nb
        self.W = np.exp(self.rho * R).ravel().tolist()   # cost multiplier e^(rho R) per cell
        self.g = [INF] * N
        self.rhs = [INF] * N
        self.goal = goal[0] * n + goal[1]
        self.start = start[0] * n + start[1]
        self.last = self.start
        self.km = 0.0
        self.rhs[self.goal] = 0.0
        self.U = []
        self.in_U = {}
        self._push(self.goal, self._key(self.goal))
        self.pending = set()
        self.expanded = 0
        self._R = R

    def on_changes(self, R, changed_cells):
        """Remember which cells changed; they are processed at the next re-plan."""
        n = self.n
        Wn = np.exp(self.rho * R).ravel()
        for r, c in changed_cells:
            i = int(r) * n + int(c)
            w = float(Wn[i])
            if w != self.W[i]:
                self.W[i] = w
                self.pending.add(i)
        self._R = R

    def plan(self, current):
        """Repair the route from `current` and return it as a list of (row, col) cells."""
        cur = int(current[0]) * self.n + int(current[1])
        self.km += self._h(self.last, cur)
        self.last = cur
        self.start = cur
        if self.pending:
            # the cost of every edge INTO a changed cell changed -> its neighbours' rhs may change
            touched = set()
            for v in self.pending:
                for u, _ in self.nb[v]:
                    touched.add(u)
            for u in touched:
                self._update_vertex(u)
            self.pending.clear()
        self._compute_shortest_path()
        return self._extract_path()

    # ---------- internals ----------
    def _h(self, a, b):
        dr = abs(self.rows[a] - self.rows[b])
        dc = abs(self.cols[a] - self.cols[b])
        return (dr + dc) + (SQRT2 - 2) * (dr if dr < dc else dc)

    def _key(self, s):
        g, rhs = self.g[s], self.rhs[s]
        m = g if g < rhs else rhs
        # rounded so that keys which are equal in exact arithmetic also compare equal
        return (round(m + self._h(self.start, s) + self.km, 9), round(m, 9))

    def _push(self, s, key):
        self.in_U[s] = key
        heapq.heappush(self.U, (key[0], key[1], s))

    def _top_key(self):
        U, in_U = self.U, self.in_U
        while U:
            k1, k2, s = U[0]
            if in_U.get(s) == (k1, k2):
                return (k1, k2)
            heapq.heappop(U)  # stale entry
        return (INF, INF)

    def _update_vertex(self, u):
        if u != self.goal:
            best = INF
            g, W = self.g, self.W
            for v, L in self.nb[u]:
                c = L * W[v] + g[v]
                if c < best:
                    best = c
            self.rhs[u] = best
        self.in_U.pop(u, None)
        if self.g[u] != self.rhs[u]:
            self._push(u, self._key(u))

    def _compute_shortest_path(self):
        guard = 0
        while self._top_key() < self._key(self.start) or self.rhs[self.start] != self.g[self.start]:
            guard += 1
            if guard > 500000 or not self.U:
                break
            k_old = self._top_key()
            k1, k2, u = heapq.heappop(self.U)
            if self.in_U.get(u) != (k1, k2):
                continue
            del self.in_U[u]
            self.expanded += 1
            k_new = self._key(u)
            if k_old < k_new:
                self._push(u, k_new)
            elif self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                for s, _ in self.nb[u]:
                    self._update_vertex(s)
            else:
                self.g[u] = INF
                self._update_vertex(u)
                for s, _ in self.nb[u]:
                    self._update_vertex(s)

    def _extract_path(self):
        if self.g[self.start] == INF:
            return None
        n = self.n
        s = self.start
        path = [(s // n, s % n)]
        seen = {s}
        g, W = self.g, self.W
        while s != self.goal:
            best, nxt = INF, None
            for v, L in self.nb[s]:
                c = L * W[v] + g[v]
                if c < best:
                    best, nxt = c, v
            if nxt is None or nxt in seen:
                return None
            path.append((nxt // n, nxt % n))
            seen.add(nxt)
            s = nxt
        return path
