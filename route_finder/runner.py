"""Mission runner: the Perception -> Cognition -> Operation loop (Chapter 3).

Every control period it
  1. reads the drone position,
  2. updates the simulated disaster (fire spreads) and the risk grid R(x),
  3. tells the planner which cells changed,
  4. checks the remaining route; if a hazard now blocks it or its risk rose, re-plans
     from the drone's current cell (D* Lite repairs, A*/RRT* start over),
  5. sends the drone towards the next waypoint,
and records everything needed for the evaluation metrics.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from . import config as C
from .metrics import mission_value, path_length, turning
from .planners.common import prune, segment_blocked, segment_max_risk


@dataclass
class Result:
    regime: str
    seed: int
    planner: str
    rho: float
    success: bool = False
    reason: str = ""
    flight_time_s: float = 0.0
    mission_score: float = 0.0
    path_length_m: float = 0.0
    turns: int = 0
    turning_deg: float = 0.0
    peak_risk: float = 0.0
    mean_risk: float = 0.0
    replans: int = 0
    initial_plan_ms: float = 0.0
    mean_replan_ms: float = 0.0
    max_replan_ms: float = 0.0
    trail: list = field(default_factory=list, repr=False)
    routes: list = field(default_factory=list, repr=False)

    def row(self):
        d = {k: v for k, v in self.__dict__.items() if k not in ("trail", "routes")}
        return d


class MissionRunner:
    def __init__(self, world, planner, rho, drone, dt=1.0, viz=None, log=None):
        self.w = world
        self.p = planner
        self.rho = rho
        self.drone = drone
        self.dt = dt
        self.viz = viz
        self.log = log or (lambda *a: None)

    # ----- helpers -----
    def _plan(self, cell, R):
        t0 = time.perf_counter()
        path = self.p.plan(cell)
        ms = (time.perf_counter() - t0) * 1000
        if path is None:
            return None, ms
        if hasattr(self.p, "_extract_path") or self.p.name == "A*":   # grid planners -> prune
            path = prune(path, R, self.w.blocked, self.rho)
        return [tuple(map(float, p)) for p in path], ms

    def _route_risk(self, pos_rc, route, idx, R):
        pts = [pos_rc] + route[idx:]
        risk = 0.0
        for a, b in zip(pts[:-1], pts[1:]):
            risk = max(risk, segment_max_risk(a, b, R))
        return risk

    def _route_blocked(self, pos_rc, route, idx):
        pts = [pos_rc] + route[idx:]
        return any(segment_blocked(a, b, self.w.blocked) for a, b in zip(pts[:-1], pts[1:]))

    # ----- main loop -----
    def run(self) -> Result:
        w = self.w
        res = Result(w.regime, w.seed, self.p.name, self.rho)
        T = w.deadline_s()
        R = w.risk(0.0)
        self.p.reset(R, w.blocked, w.start, w.goal)
        route, ms = self._plan(w.start, R)
        res.initial_plan_ms = ms
        if route is None:
            res.reason = "no route"
            return res
        planned_risk = self._route_risk(tuple(map(float, w.start)), route, 1, R)
        res.routes.append((0.0, list(route)))
        idx = 1
        self.drone.start_route([w.cell_to_local(p) for p in route])
        self.log(f"Initial route: {len(route)} waypoints, planned in {ms:.1f} ms")
        replan_ms = []
        risks = []
        trail = []
        goal_ne = w.cell_to_local(w.goal)
        while True:
            t = self.drone.now()
            pos = self.drone.position()
            pos_rc = w.local_to_cell(pos)
            cell = w.nearest_cell(pos_rc)
            trail.append(pos)
            R_new = w.risk(t)
            changed = np.argwhere(np.abs(R_new - R) > 0.005)
            R = R_new
            if len(changed):
                self.p.on_changes(R, changed)
            here = float(R[cell])
            risks.append(here)
            if self.viz:
                self.viz.update(t, R, route, idx, trail, res.replans, self.drone, risks=risks)

            # --- outcome checks ---
            if here >= C.FATAL_RISK and not w.blocked[cell]:
                res.reason = "drone entered fire"
                break
            if math.dist(pos, goal_ne) <= C.GOAL_RADIUS_M:
                res.success = True
                res.reason = "reached victims"
                break
            if t > w.max_time():
                res.reason = "timeout"
                break

            # --- re-plan if the remaining route became worse ---
            risk_now = self._route_risk(pos_rc, route, idx, R)
            must = self._route_blocked(pos_rc, route, idx)
            if self.rho > 0 and risk_now > planned_risk + C.REPLAN_RISK_INCREASE:
                must = True
            if must:
                new_route, ms = self._plan(cell, R)
                replan_ms.append(ms)
                res.replans += 1
                if new_route is not None:
                    route = [pos_rc] + new_route[1:] if len(new_route) > 1 else new_route
                    idx = 1
                    planned_risk = self._route_risk(pos_rc, route, idx, R)
                    res.routes.append((t, list(route)))
                    self.drone.reroute([w.cell_to_local(p) for p in route])
                    self.log(f"t={t:5.1f}s  hazard on route -> re-planned in {ms:.1f} ms ({len(route)} waypoints)")
                else:
                    self.log(f"t={t:5.1f}s  no safe route right now - holding course")

            # --- waypoint following ---
            while idx < len(route) - 1 and math.dist(pos, w.cell_to_local(route[idx])) <= C.WAYPOINT_RADIUS_M:
                idx += 1
            target = w.cell_to_local(route[min(idx, len(route) - 1)])
            if self.drone.guided:
                self.drone.goto(*target)
            self.drone.step(self.dt)

        res.flight_time_s = self.drone.now()
        res.mission_score = mission_value(res.flight_time_s, T) if res.success else 0.0
        res.path_length_m = path_length(trail)
        flown_wps = [p for _, r in res.routes for p in r]
        res.turns, res.turning_deg = turning([w.cell_to_local(p) for p in res.routes[-1][1]]) if res.routes else (0, 0.0)
        res.peak_risk = max(risks) if risks else 0.0
        res.mean_risk = float(np.mean(risks)) if risks else 0.0
        if replan_ms:
            res.mean_replan_ms = float(np.mean(replan_ms))
            res.max_replan_ms = float(np.max(replan_ms))
        res.trail = trail
        self.drone.finish(res.success)
        if self.viz:
            self.viz.update(res.flight_time_s, R, route, idx, trail, res.replans, self.drone, final=res, risks=risks)
        del flown_wps
        return res
