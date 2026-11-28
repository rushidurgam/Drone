"""Mission value M(t) and the six evaluation metrics (Chapter 5)."""
from __future__ import annotations

import math


def mission_value(t: float, deadline: float) -> float:
    """M(t) = max(0, 1 - (t/T)^2): starts at 1, reaches 0 at the deadline T."""
    return max(0.0, 1.0 - (t / deadline) ** 2)


def turning(points):
    """Number of turns (> 15 degrees) and total turning angle in degrees along a polyline."""
    turns, total = 0, 0.0
    for i in range(1, len(points) - 1):
        a = (points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        b = (points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
        na, nb = math.hypot(*a), math.hypot(*b)
        if na < 1e-6 or nb < 1e-6:
            continue
        cosang = max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / (na * nb)))
        ang = math.degrees(math.acos(cosang))
        total += ang
        if ang > 15:
            turns += 1
    return turns, total


def path_length(points):
    return sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))
