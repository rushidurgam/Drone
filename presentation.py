"""ONE-CLICK PRESENTATION  (started by RUN_PRESENTATION.bat)

1. Opens Mission Planner if it is not already open.
2. Waits for the simulated drone (Mission Planner -> SIMULATION -> Multirotor).
3. Flies the emergency mission with the live risk map (simulation sped up).
4. If the simulator is not available or anything fails, runs the offline demo instead,
   so the presentation never gets stuck.
5. Opens the benchmark result graphs and prints the summary table.

Change the settings below if you want a different scenario.
"""
import csv
import glob
import os
import socket
import subprocess
import sys
import time

# ------------------------------- settings -------------------------------
SCENARIO = "corridor_blockage"   # "corridor_blockage", "spreading_fire" or "static_clutter"
SEED = 1
RHO = 2.0
SPEEDUP = 2                      # simulator runs 2x faster -> the flight takes about half the time
WAIT_FOR_SIMULATOR_S = 180       # how long to wait for Mission Planner's simulation before using the offline demo
SIM_PORT = 5762
MISSION_PLANNER_PATHS = [
    r"C:\Program Files (x86)\Mission Planner\MissionPlanner.exe",
    r"C:\Program Files\Mission Planner\MissionPlanner.exe",
    os.path.expandvars(r"%LOCALAPPDATA%\Mission Planner\MissionPlanner.exe"),
]
# -------------------------------------------------------------------------

HERE = os.path.dirname(os.path.abspath(__file__))
PY = sys.executable


def banner(text):
    print("\n" + "=" * 72 + f"\n  {text}\n" + "=" * 72, flush=True)


def simulator_ready(port=None):
    try:
        with socket.create_connection(("127.0.0.1", port or SIM_PORT), timeout=1):
            return True
    except OSError:
        return False


def mission_planner_running():
    if os.name != "nt":
        return False
    try:
        out = subprocess.run(["tasklist", "/FI", "IMAGENAME eq MissionPlanner.exe"], capture_output=True, text=True).stdout
        return "MissionPlanner.exe" in out
    except Exception:
        return False


def open_mission_planner():
    if os.name != "nt" or mission_planner_running():
        return
    for p in MISSION_PLANNER_PATHS:
        if os.path.exists(p):
            print(f"Opening Mission Planner: {p}")
            subprocess.Popen([p], cwd=os.path.dirname(p))
            return
    print("Mission Planner was not found in the usual folders - please open it yourself.")


def wait_for_simulator():
    if simulator_ready():
        print("Simulated drone found.")
        return True
    print("Waiting for the simulated drone ...")
    print("   In Mission Planner click:  SIMULATION  ->  Multirotor")
    print(f"   (the offline demo starts automatically if nothing is found within {WAIT_FOR_SIMULATOR_S} s)")
    end = time.time() + WAIT_FOR_SIMULATOR_S
    last = 0
    while time.time() < end:
        if simulator_ready():
            print("Simulated drone found - giving it a few seconds to finish starting ...")
            time.sleep(8)
            return True
        if time.time() - last > 15:
            print(f"   ... still waiting ({int(end - time.time())} s left)")
            last = time.time()
        time.sleep(2)
    return False


def run(script, *args):
    return subprocess.call([PY, os.path.join(HERE, script), *map(str, args)], cwd=HERE)


def show_results():
    banner("RESULTS: benchmarks (3 scenarios x 5 risk weights x 3 planners x 20 seeds)")
    folder = os.path.join(HERE, "results")
    if not os.path.exists(os.path.join(folder, "benchmark_summary.csv")):
        folder = os.path.join(HERE, "docs", "sample_results")
    summary = os.path.join(folder, "benchmark_summary.csv")
    if os.path.exists(summary):
        rows = list(csv.DictReader(open(summary)))
        rhos = sorted({float(r["rho"]) for r in rows})
        for regime in ["static_clutter", "spreading_fire", "corridor_blockage"]:
            print(f"\n  Mean mission score - {regime.replace('_', ' ')}")
            print("    " + " " * 24 + "".join(f"{'rho=' + format(r, 'g'):>9}" for r in rhos))
            for planner in ["Risk-Weighted D* Lite", "A*", "RRT*"]:
                vals = []
                for rho in rhos:
                    v = [r["mission_score_mean"] for r in rows if r["regime"] == regime and r["planner"] == planner and float(r["rho"]) == rho]
                    vals.append(float(v[0]) if v else float("nan"))
                print(f"    {planner:24s}" + "".join(f"{v:9.2f}" for v in vals))
        times = {}
        for r in rows:
            if float(r["rho"]) > 0 and float(r["replans_mean"]) > 0:
                times.setdefault(r["planner"], []).append(float(r["mean_replan_ms_mean"]))
        print("\n  Mean re-planning time: " + ",  ".join(f"{k} {sum(v) / len(v):.1f} ms" for k, v in times.items()))
    for name in ["plot_mission_score.png", "plot_success_rate.png", "plot_replan_time.png"]:
        path = os.path.join(folder, name)
        if os.path.exists(path):
            if os.name == "nt":
                os.startfile(path)  # opens in the Windows photo viewer
            else:
                print(f"  graph: {path}")


def main():
    offline_only = "--offline" in sys.argv
    banner("AUTONOMOUS DRONE-BASED EMERGENCY ROUTE FINDER  -  RNSIT, Dept. of CSE")
    flown = False
    if not offline_only:
        open_mission_planner()
        if wait_for_simulator():
            banner(f"LIVE FLIGHT in Mission Planner  |  scenario: {SCENARIO}  |  rho = {RHO}  |  speed x{SPEEDUP}")
            print("Close the risk-map window after landing to continue.\n")
            code = run("fly_mission_planner.py", "--regime", SCENARIO, "--seed", SEED, "--rho", RHO, "--speedup", SPEEDUP)
            flown = code == 0
            if not flown:
                print("\nThe flight did not complete - switching to the offline demo.")
        else:
            print("\nNo simulated drone found - switching to the offline demo.")
    if not flown:
        banner(f"OFFLINE DEMO  |  scenario: {SCENARIO}  |  rho = {RHO}")
        print("Close the risk-map window when it finishes to continue.\n")
        run("run_offline_demo.py", "--regime", SCENARIO, "--seed", SEED, "--rho", RHO)
    show_results()
    banner("DONE - thank you!")


if __name__ == "__main__":
    main()
