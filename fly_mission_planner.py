"""Fly the emergency route on the simulated drone in Mission Planner (ArduPilot SITL).

Before running:  Mission Planner -> SIMULATION tab -> Multirotor -> wait until the drone shows on the map.

What it does
  1. connects to the simulated drone on TCP port 5762 (Mission Planner keeps 5760),
  2. builds the disaster scenario around the drone's home position,
  3. uploads the collapsed buildings / no-fly zones as exclusion geofences (shown on the map),
  4. plans the route with Risk-Weighted D* Lite and uploads it as a mission,
  5. arms, takes off (GUIDED) and flies the mission in AUTO,
  6. spreads the fire in real time; when it reaches the route, repairs the route and
     sends the new waypoints in GUIDED mode,
  7. lands at the victims' location and saves the results.

Examples
    python fly_mission_planner.py
    python fly_mission_planner.py --regime corridor_blockage --rho 2 --seed 3
"""
import argparse
import csv
import json
import os
import time

from route_finder import config as C
from route_finder.drones import MavDrone
from route_finder.planners import make_planner
from route_finder.runner import MissionRunner
from route_finder.world import REGIMES, generate


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default=C.DEFAULT_CONNECTION, help="MAVLink connection (default tcp:127.0.0.1:5762)")
    ap.add_argument("--regime", choices=REGIMES, default="spreading_fire")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--planner", choices=["dstar", "astar", "rrtstar"], default="dstar")
    ap.add_argument("--rho", type=float, default=C.DEFAULT_RHO)
    ap.add_argument("--alt", type=float, default=C.FLIGHT_ALT_M)
    ap.add_argument("--no-fences", action="store_true", help="do not upload geofences")
    ap.add_argument("--no-plot", action="store_true", help="no live risk-map window")
    ap.add_argument("--speedup", type=float, default=1.0, help="run the simulator N times faster (e.g. 2)")
    args = ap.parse_args()

    if args.no_plot:
        import matplotlib
        matplotlib.use("Agg")
    os.makedirs("results", exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    world = generate(args.regime, args.seed)
    planner = make_planner(args.planner, args.rho, args.seed)
    log_lines = []

    def log(msg):
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        log_lines.append(line)

    drone = MavDrone(args.connect, alt=args.alt, log=log)
    drone.prepare()
    if args.speedup > 1:
        drone.set_speedup(args.speedup)
    if not args.no_fences:
        drone.upload_fences(world.polygons_local())
    log(f"Scenario {args.regime} (seed {args.seed}); planner {planner.name}; rho = {args.rho}")
    log(f"Victims are {world.straight_distance_m():.0f} m away; deadline T = {world.deadline_s():.0f} s")

    viz = None
    if not args.no_plot:
        from route_finder.viz import LiveView
        viz = LiveView(world, title="Live risk map - Mission Planner flight", every=2,
                       save_path=f"results/flight_{stamp}.png")

    drone.take_off()
    res = MissionRunner(world, planner, args.rho, drone, dt=0.5, viz=viz, log=log).run()

    log(f"RESULT: {res.reason}; flight {res.flight_time_s:.1f} s; mission value M = {res.mission_score:.2f}; "
        f"re-plans {res.replans}; peak risk {res.peak_risk:.2f}")
    with open(f"results/flight_{stamp}.json", "w") as f:
        json.dump(res.row() | {"connection": args.connect, "home": [drone.home_lat, drone.home_lon]}, f, indent=2)
    with open(f"results/flight_{stamp}_track.csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["north_m", "east_m", "lat", "lon"])
        for n, e in res.trail:
            lat, lon = drone.local_to_gps(n, e)
            wr.writerow([f"{n:.2f}", f"{e:.2f}", f"{lat:.7f}", f"{lon:.7f}"])
    with open(f"results/flight_{stamp}.log", "w") as f:
        f.write("\n".join(log_lines))
    if args.speedup > 1:
        drone.set_speedup(1)
    log(f"Saved results/flight_{stamp}.*")
    if viz is not None:
        print("Close the plot window to exit.")
        viz.hold()


if __name__ == "__main__":
    main()
