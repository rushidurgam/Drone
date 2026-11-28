"""Project-wide settings for the Autonomous Drone-Based Emergency Route Finder.

All distances are in metres, all times in seconds.
Change values here to experiment; every script reads from this file.
"""

# ---- Disaster area (risk grid) ----
GRID_SIZE = 50          # 50 x 50 cells
CELL_SIZE_M = 10.0      # each cell is 10 m x 10 m  -> 500 m x 500 m area
START_CELL = (3, 3)     # base (row = north index, col = east index); the drone's home
GOAL_CELL = (46, 46)    # victims' location

# ---- Flight ----
FLIGHT_ALT_M = 30.0     # fixed flight altitude above home
DRONE_SPEED_MS = 8.0    # cruise ground speed
WAYPOINT_RADIUS_M = 4.0 # waypoint counts as reached inside this distance
GOAL_RADIUS_M = 6.0

# ---- Risk model ----
FATAL_RISK = 0.95       # entering a cell with risk >= this (fire core) = drone lost
SMOKE_PEAK = 0.6        # risk at the edge of a fire, fading to 0 across the smoke ring
SMOKE_WIDTH_M = 60.0    # width of the smoke ring around every fire

# ---- Planner ----
RHO_VALUES = [0.0, 0.5, 1.0, 2.0, 5.0]   # risk weights we sweep
DEFAULT_RHO = 2.0
PRUNE_TOLERANCE = 1.05  # a line-of-sight shortcut may cost at most 5 % more than the grid path
REPLAN_RISK_INCREASE = 0.10  # re-plan if risk along the remaining route rises by more than this

# ---- Mission value M(t) = max(0, 1 - (t/T)^2) ----
DEADLINE_FACTOR = 2.0   # T = DEADLINE_FACTOR x (straight-line distance / speed)

# ---- MAVLink / Mission Planner ----
DEFAULT_CONNECTION = "tcp:127.0.0.1:5762"  # Mission Planner itself uses port 5760
