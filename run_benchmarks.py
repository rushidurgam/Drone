"""Benchmarks (Chapter 5): 3 regimes x 5 risk weights x 3 planners x N seeded runs.

Uses the fast Python drone (no Mission Planner).  Writes
    results/benchmark_runs.csv      one row per run
    results/benchmark_summary.csv   mean and standard deviation per (regime, planner, rho)
    results/plot_mission_score.png  mission score vs rho      (the main hypothesis)
    results/plot_success_rate.png   success rate vs rho
    results/plot_replan_time.png    re-planning time per planner

Examples
    python run_benchmarks.py                     (20 seeds, all planners - takes a while)
    python run_benchmarks.py --seeds 5           (quick check)
    python run_benchmarks.py --planners dstar,astar
"""
import argparse
import csv
import itertools
import os
import time
from multiprocessing import Pool, cpu_count

import numpy as np

from route_finder import config as C
from route_finder.drones import SimDrone
from route_finder.planners import make_planner
from route_finder.runner import MissionRunner
from route_finder.world import REGIMES, generate

NAMES = {"dstar": "Risk-Weighted D* Lite", "astar": "A*", "rrtstar": "RRT*"}


def one_run(job):
    regime, seed, pkey, rho = job
    world = generate(regime, seed)
    planner = make_planner(pkey, rho, seed)
    drone = SimDrone(world.cell_to_local(world.start))
    res = MissionRunner(world, planner, rho, drone, dt=1.0).run()
    return res.row()


def summarise(rows):
    keys = ["success", "mission_score", "flight_time_s", "path_length_m", "turns", "turning_deg",
            "peak_risk", "mean_risk", "replans", "initial_plan_ms", "mean_replan_ms"]
    groups = {}
    for r in rows:
        groups.setdefault((r["regime"], r["planner"], r["rho"]), []).append(r)
    out = []
    for (regime, planner, rho), rs in sorted(groups.items()):
        d = {"regime": regime, "planner": planner, "rho": rho, "runs": len(rs)}
        for k in keys:
            vals = np.array([float(x[k]) for x in rs])
            if k == "mean_replan_ms":
                vals = np.array([float(x[k]) for x in rs if x["replans"] > 0]) if any(x["replans"] > 0 for x in rs) else np.array([0.0])
            d[k + "_mean"] = round(float(vals.mean()), 4)
            d[k + "_std"] = round(float(vals.std()), 4)
        out.append(d)
    return out


def plots(summary, planners):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {"Risk-Weighted D* Lite": "#1F4E9C", "A*": "#222222", "RRT*": "#D9622B"}
    styles = {"Risk-Weighted D* Lite": "-", "A*": "--", "RRT*": ":"}
    rhos = C.RHO_VALUES
    for metric, label, fname in [("mission_score", "Mission score M(t)", "plot_mission_score.png"),
                                 ("success", "Success rate", "plot_success_rate.png")]:
        fig, axs = plt.subplots(1, len(REGIMES), figsize=(13, 4), sharey=True)
        for ax, regime in zip(axs, REGIMES):
            for p in planners:
                name = NAMES[p]
                ys = [next((s[metric + "_mean"] for s in summary if s["regime"] == regime and s["planner"] == name and s["rho"] == r), np.nan) for r in rhos]
                es = [next((s[metric + "_std"] for s in summary if s["regime"] == regime and s["planner"] == name and s["rho"] == r), np.nan) for r in rhos]
                ax.errorbar(range(len(rhos)), ys, yerr=es, label=name, color=colors[name], ls=styles[name],
                            marker="o", ms=6, capsize=3, lw=2)
            ax.set_xticks(range(len(rhos)))
            ax.set_xticklabels([str(r) for r in rhos])
            ax.set_xlabel("Risk weight ρ")
            ax.set_title(regime.replace("_", " "), fontweight="bold")
            ax.set_ylim(0, 1.05)
            ax.grid(axis="y", color="#DDDDDD")
        axs[0].set_ylabel(label)
        axs[-1].legend(frameon=False)
        fig.suptitle(f"{label} vs risk weight (mean ± std over seeded runs)", fontweight="bold")
        fig.tight_layout()
        fig.savefig(os.path.join("results", fname), dpi=150)
        plt.close(fig)
    # replanning time
    fig, ax = plt.subplots(figsize=(6, 4))
    names = [NAMES[p] for p in planners]
    vals = []
    for name in names:
        v = [s["mean_replan_ms_mean"] for s in summary if s["planner"] == name and s["rho"] > 0 and s["replans_mean"] > 0]
        vals.append(float(np.mean(v)) if v else 0.0)
    ax.bar(names, vals, color=[colors[n] for n in names])
    for i, v in enumerate(vals):
        ax.text(i, v, f"{v:.1f} ms", ha="center", va="bottom")
    ax.set_ylabel("Mean re-planning time (ms)")
    ax.set_title("Time to repair the route after a hazard change", fontweight="bold")
    ax.grid(axis="y", color="#DDDDDD")
    fig.tight_layout()
    fig.savefig(os.path.join("results", "plot_replan_time.png"), dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--planners", default="dstar,astar,rrtstar")
    ap.add_argument("--regimes", default=",".join(REGIMES))
    ap.add_argument("--workers", type=int, default=max(1, cpu_count() - 1))
    args = ap.parse_args()
    planners = args.planners.split(",")
    regimes = args.regimes.split(",")
    jobs = list(itertools.product(regimes, range(1, args.seeds + 1), planners, C.RHO_VALUES))
    os.makedirs("results", exist_ok=True)
    print(f"Running {len(jobs)} simulated missions on {args.workers} worker(s) ...")
    t0 = time.time()
    rows = []
    with Pool(args.workers) as pool:
        for i, row in enumerate(pool.imap_unordered(one_run, jobs, chunksize=2), 1):
            rows.append(row)
            if i % 25 == 0 or i == len(jobs):
                print(f"  {i}/{len(jobs)} done ({time.time() - t0:.0f} s)")
    rows.sort(key=lambda r: (r["regime"], r["planner"], r["rho"], r["seed"]))
    with open("results/benchmark_runs.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)
    summary = summarise(rows)
    with open("results/benchmark_summary.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        wr.writeheader()
        wr.writerows(summary)
    plots(summary, planners)
    print("\nMean mission score (rows: planner, columns: rho)")
    for regime in regimes:
        print(f"\n  {regime}")
        print("    " + " " * 24 + "".join(f"{r:>8}" for r in C.RHO_VALUES))
        for p in planners:
            vals = [next((s["mission_score_mean"] for s in summary if s["regime"] == regime and s["planner"] == NAMES[p] and s["rho"] == r), float("nan")) for r in C.RHO_VALUES]
            print(f"    {NAMES[p]:24s}" + "".join(f"{v:8.2f}" for v in vals))
    print(f"\nSaved results/benchmark_runs.csv, benchmark_summary.csv and plots ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
