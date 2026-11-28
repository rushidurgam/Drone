"""Shared helpers: grid moves, risk-weighted step cost, line-of-sight pruning."""
from __future__ import annotations

import math

import numpy as np

from .. import config as C

SQRT2 = math.sqrt(2.0)
MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]
INF = float("inf")


def octile(a, b) -> float:
    """Admissible heuristic: shortest grid distance ignoring risk (cost multiplier is always >= 1)."""
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dr + dc) + (SQRT2 - 2) * min(dr, dc)


def step_cost(length: float, risk: float, rho: float) -> float:
    """step cost = step length x e^(rho * R(x))"""
    return length * math.exp(rho * risk)


def segment_samples(p, q, step=0.25):
    """Points every `step` cells along the straight segment p -> q (fractional grid coordinates)."""
    L = math.dist(p, q)
    k = max(1, int(math.ceil(L / step)))
    t = np.linspace(0.0, 1.0, k + 1)
    rows = p[0] + (q[0] - p[0]) * t
    cols = p[1] + (q[1] - p[1]) * t
    return rows, cols, L


def segment_cost(p, q, R, blocked, rho, step=0.25):
    """Risk-weighted cost of flying straight from p to q; INF if it crosses a blocked cell."""
    rows, cols, L = segment_samples(p, q, step)
    n = R.shape[0]
    ri = np.clip(np.rint(rows).astype(int), 0, n - 1)
    ci = np.clip(np.rint(cols).astype(int), 0, n - 1)
    if blocked[ri, ci].any():
        return INF
    risks = R[ri, ci]
    seg = L / (len(rows) - 1) if len(rows) > 1 else 0.0
    # trapezoid over samples
    w = np.exp(rho * risks)
    return float(seg * (w[:-1] + w[1:]).sum() / 2.0) if len(w) > 1 else 0.0


def segment_max_risk(p, q, R, step=0.5):
    rows, cols, _ = segment_samples(p, q, step)
    n = R.shape[0]
    ri = np.clip(np.rint(rows).astype(int), 0, n - 1)
    ci = np.clip(np.rint(cols).astype(int), 0, n - 1)
    return float(R[ri, ci].max())


def segment_blocked(p, q, blocked, step=0.25):
    rows, cols, _ = segment_samples(p, q, step)
    n = blocked.shape[0]
    ri = np.clip(np.rint(rows).astype(int), 0, n - 1)
    ci = np.clip(np.rint(cols).astype(int), 0, n - 1)
    return bool(blocked[ri, ci].any())


def path_cost(path, R, blocked, rho):
    return sum(segment_cost(path[i], path[i + 1], R, blocked, rho) for i in range(len(path) - 1))


def prune(path, R, blocked, rho, tol=C.PRUNE_TOLERANCE):
    """Line-of-sight pruning (Theta*-style post-processing).

    Keeps only the turning points: from each anchor, jump to the farthest later point that can be
    reached in a straight line without crossing a blocked cell and without costing more than
    `tol` x the grid path between them.  Result: a short list of waypoints.
    """
    if len(path) <= 2:
        return list(path)
    path = [tuple(map(float, p)) for p in path]
    # cumulative grid-path cost for quick sub-path cost lookup
    cum = [0.0]
    for i in range(len(path) - 1):
        cum.append(cum[-1] + segment_cost(path[i], path[i + 1], R, blocked, rho))
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        best = i + 1
        for j in range(len(path) - 1, i + 1, -1):
            c = segment_cost(path[i], path[j], R, blocked, rho)
            if c <= (cum[j] - cum[i]) * tol + 1e-9:
                best = j
                break
        out.append(path[best])
        i = best
    return out
