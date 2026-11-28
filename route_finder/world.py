"""Simulated disaster environment: hazards, fire spread and the risk grid R(x).

The world is a GRID_SIZE x GRID_SIZE grid of CELL_SIZE_M cells.
Cell (row, col): row grows to the NORTH, col grows to the EAST.
The drone's home (Mission Planner SITL home) is the centre of START_CELL.

Hazard layers (Chapter 3 of the synopsis):
  R_fire     - 1.0 inside each fire's current radius (fire core, fatal)
  R_smoke    - SMOKE_PEAK at the fire edge, fading to 0 across SMOKE_WIDTH_M
  R_collapse - collapsed buildings: impassable
  R_nfz      - no-fly zones: impassable
R(x) = max of all layers.  Impassable cells are also marked in `blocked`.

Three test regimes:
  static_clutter     - many buildings, fires that do not grow
  spreading_fire     - fires that grow every second
  corridor_blockage  - a new fire suddenly appears across the direct corridor
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import config as C

REGIMES = ["static_clutter", "spreading_fire", "corridor_blockage"]


@dataclass
class Fire:
    row: float          # centre (cell units, may be fractional)
    col: float
    r0_m: float         # initial radius in metres
    growth_ms: float    # radius growth in metres per second
    start_s: float = 0  # time the fire appears
    r_max_m: float = 1e9

    def radius_m(self, t: float) -> float:
        if t < self.start_s:
            return 0.0
        return min(self.r0_m + self.growth_ms * (t - self.start_s), self.r_max_m)


@dataclass
class Rect:
    """Axis-aligned block of cells [r0, r1) x [c0, c1)."""
    r0: int
    c0: int
    r1: int
    c1: int
    kind: str  # "collapse" or "nfz"


@dataclass
class World:
    regime: str
    seed: int
    n: int = C.GRID_SIZE
    cell: float = C.CELL_SIZE_M
    start: tuple = C.START_CELL
    goal: tuple = C.GOAL_CELL
    fires: list = field(default_factory=list)
    rects: list = field(default_factory=list)

    def __post_init__(self):
        self.blocked = np.zeros((self.n, self.n), dtype=bool)
        for r in self.rects:
            self.blocked[r.r0:r.r1, r.c0:r.c1] = True
        self.blocked[self.start] = False
        self.blocked[self.goal] = False
        yy, xx = np.mgrid[0:self.n, 0:self.n]
        self._yy = yy.astype(float)
        self._xx = xx.astype(float)

    # ---------- risk ----------
    def risk(self, t: float) -> np.ndarray:
        """Risk grid R(x) in [0, 1] at time t (seconds since the mission started)."""
        R = np.zeros((self.n, self.n), dtype=float)
        for f in self.fires:
            rad = f.radius_m(t)
            if rad <= 0:
                continue
            d = np.hypot(self._yy - f.row, self._xx - f.col) * self.cell
            fire = np.where(d <= rad, 1.0, 0.0)
            smoke = np.where(d > rad, np.clip(C.SMOKE_PEAK * (1 - (d - rad) / C.SMOKE_WIDTH_M), 0, C.SMOKE_PEAK), 0.0)
            R = np.maximum(R, np.maximum(fire, smoke))
        R = np.round(R * 20.0) / 20.0   # risk is reported in 5 % steps (like a real hazard map)
        R[self.blocked] = 1.0
        return R

    def max_time(self) -> float:
        return 3 * self.deadline_s()

    # ---------- geometry ----------
    def straight_distance_m(self) -> float:
        return math.dist(self.start, self.goal) * self.cell

    def deadline_s(self) -> float:
        return C.DEADLINE_FACTOR * self.straight_distance_m() / C.DRONE_SPEED_MS

    def cell_to_local(self, rc) -> tuple:
        """Grid cell (row, col) -> local metres (north, east) relative to home."""
        return ((rc[0] - self.start[0]) * self.cell, (rc[1] - self.start[1]) * self.cell)

    def local_to_cell(self, ne) -> tuple:
        """Local metres (north, east) -> fractional grid coordinates (row, col)."""
        return (ne[0] / self.cell + self.start[0], ne[1] / self.cell + self.start[1])

    def nearest_cell(self, rc) -> tuple:
        r = int(round(min(max(rc[0], 0), self.n - 1)))
        c = int(round(min(max(rc[1], 0), self.n - 1)))
        return (r, c)

    def polygons_local(self):
        """Corners (north, east metres) of every collapsed building / no-fly zone, for geofences."""
        polys = []
        for r in self.rects:
            n0, e0 = self.cell_to_local((r.r0 - 0.5, r.c0 - 0.5))
            n1, e1 = self.cell_to_local((r.r1 - 0.5, r.c1 - 0.5))
            polys.append((r.kind, [(n0, e0), (n0, e1), (n1, e1), (n1, e0)]))
        return polys


# ---------- scenario generator ----------
def _point_on_line(world_start, world_goal, frac, offset_cells):
    (r0, c0), (r1, c1) = world_start, world_goal
    r = r0 + (r1 - r0) * frac
    c = c0 + (c1 - c0) * frac
    # perpendicular unit vector
    dr, dc = (r1 - r0), (c1 - c0)
    L = math.hypot(dr, dc)
    pr, pc = -dc / L, dr / L
    return r + pr * offset_cells, c + pc * offset_cells


def _clear_of(rc, points, radius):
    return all(math.dist(rc, p) > radius for p in points)


def generate(regime: str, seed: int) -> World:
    """Seed-reproducible disaster scenario. Same (regime, seed) -> same world."""
    if regime not in REGIMES:
        raise ValueError(f"regime must be one of {REGIMES}")
    rng = np.random.default_rng(seed * 1000 + REGIMES.index(regime))
    n, start, goal = C.GRID_SIZE, C.START_CELL, C.GOAL_CELL
    keep_clear = [start, goal]

    rects = []
    n_buildings = 14 if regime == "static_clutter" else 7
    tries = 0
    while len([r for r in rects if r.kind == "collapse"]) < n_buildings and tries < 500:
        tries += 1
        h, w = rng.integers(3, 8, size=2)
        r0, c0 = rng.integers(1, n - 8, size=2)
        centre = (r0 + h / 2, c0 + w / 2)
        if _clear_of(centre, keep_clear, 8):
            rects.append(Rect(int(r0), int(c0), int(r0 + h), int(c0 + w), "collapse"))
    for _ in range(int(rng.integers(1, 3))):
        for _try in range(100):
            h, w = rng.integers(5, 10, size=2)
            r0, c0 = rng.integers(1, n - 11, size=2)
            centre = (r0 + h / 2, c0 + w / 2)
            if _clear_of(centre, keep_clear, 10):
                rects.append(Rect(int(r0), int(c0), int(r0 + h), int(c0 + w), "nfz"))
                break

    fires = []

    def fire_limit(row, col):
        # a fire never grows over the base or the victims
        d = min(math.dist((row, col), start), math.dist((row, col), goal)) * C.CELL_SIZE_M
        return max(d - C.SMOKE_WIDTH_M * 0.5 - 20.0, 15.0)

    if regime == "static_clutter":
        for _ in range(2):
            r, c = _point_on_line(start, goal, rng.uniform(0.3, 0.7), rng.uniform(-8, 8))
            fires.append(Fire(r, c, rng.uniform(25, 45), 0.0, 0.0, fire_limit(r, c)))
    elif regime == "spreading_fire":
        for _ in range(int(rng.integers(2, 4))):
            r, c = _point_on_line(start, goal, rng.uniform(0.25, 0.75), rng.uniform(-10, 10))
            fires.append(Fire(r, c, rng.uniform(20, 40), rng.uniform(0.5, 1.0), 0.0, fire_limit(r, c)))
    else:  # corridor_blockage
        r, c = _point_on_line(start, goal, rng.uniform(0.3, 0.4), rng.uniform(-12, 12))
        fires.append(Fire(r, c, rng.uniform(25, 40), 0.3, 0.0, fire_limit(r, c)))
        r, c = _point_on_line(start, goal, rng.uniform(0.5, 0.65), rng.uniform(-3, 3))
        fires.append(Fire(r, c, rng.uniform(50, 70), 1.0, rng.uniform(12, 20), fire_limit(r, c)))

    return World(regime=regime, seed=seed, fires=fires, rects=rects)
