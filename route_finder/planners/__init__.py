from .astar import AStarPlanner
from .dstar_lite import DStarLitePlanner
from .rrt_star import RRTStarPlanner

PLANNERS = {"dstar": DStarLitePlanner, "astar": AStarPlanner, "rrtstar": RRTStarPlanner}


def make_planner(key: str, rho: float, seed: int = 0):
    if key == "rrtstar":
        return RRTStarPlanner(rho, seed=seed)
    return PLANNERS[key](rho)
