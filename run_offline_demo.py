"""Offline demo - no Mission Planner needed.

Shows the whole idea on a live risk map: the fire spreads, the drone follows the
Risk-Weighted D* Lite route and repairs it whenever the fire reaches the route.

Examples
    python run_offline_demo.py
    python run_offline_demo.py --regime corridor_blockage --rho 2 --seed 3
    python run_offline_demo.py --planner astar --rho 0      (risk-blind A*: watch it fly into the fire)
"""
import argparse
import os

from route_finder import config as C
from route_finder.drones import SimDrone
from route_finder.planners import make_planner
from route_finder.runner import MissionRunner
from route_finder.world import REGIMES, generate


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--regime", choices=REGIMES, default="spreading_fire")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--planner", choices=["dstar", "astar", "rrtstar"], default="dstar")
    ap.add_argument("--rho", type=float, default=C.DEFAULT_RHO)
    ap.add_argument("--speed", type=float, default=4.0, help="playback speed (simulated seconds per real second / dt)")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    if args.no_plot:
        import matplotlib
        matplotlib.use("Agg")
    world = generate(args.regime, args.seed)
    planner = make_planner(args.planner, args.rho, args.seed)
    os.makedirs("results", exist_ok=True)
    viz = None
    if not args.no_plot:
        from route_finder.viz import LiveView
        viz = LiveView(world, title=f"Offline demo - {planner.name}, rho={args.rho}",
                       save_path=f"results/offline_{args.regime}_{args.planner}_rho{args.rho}_seed{args.seed}.png")

    class PacedSimDrone(SimDrone):
        def step(self, dt):
            super().step(dt)
            if viz is not None:
                import matplotlib.pyplot as plt
                plt.pause(dt / max(args.speed, 0.1))

    drone = PacedSimDrone(world.cell_to_local(world.start))
    print(f"Scenario: {args.regime} (seed {args.seed}) | planner: {planner.name} | rho = {args.rho}")
    print(f"Deadline T = {world.deadline_s():.0f} s")
    res = MissionRunner(world, planner, args.rho, drone, dt=1.0, viz=viz, log=print).run()
    print("\n=== Result ===")
    for k, v in res.row().items():
        print(f"  {k:16s}: {v:.3f}" if isinstance(v, float) else f"  {k:16s}: {v}")
    if viz is not None:
        print("\nClose the plot window to exit.")
        viz.hold()


if __name__ == "__main__":
    main()
