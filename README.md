# Autonomous Drone-Based Emergency Route Finder

Skill Lab 25BCSSL003 · Dept. of CSE, RNS Institute of Technology · 2026-2027
Team: Rushi D (1RX25CS179) · Shreyas K (1RN25CY106) · Aniket Roy (1RN25CS026) · Darshan A (1IB25CS052)
Faculty coordinator: Mr. Vivek Sharma

The drone finds a **safe and fast route** through a **simulated disaster** (spreading fire, smoke,
collapsed buildings, no-fly zones), **repairs the route in flight** when the fire spreads, and flies it
on a **simulated quadcopter in Mission Planner** (ArduPilot SITL).

- **Mission Planner** simulates the **drone** (the real ArduPilot autopilot with a physics model).
- **Our Python program** simulates the **disaster** and plans the route.
- They talk over **MAVLink** (TCP port 5762).

---

## Presentation day: ONE CLICK

**Double-click `RUN_PRESENTATION.bat`.** That's it. It does everything in order:
1. installs the project automatically the first time (needs internet only that once),
2. opens Mission Planner if it isn't already open,
3. waits for the simulated drone. In Mission Planner click **SIMULATION → Multirotor**
   (this is the only click inside Mission Planner, and you can do it before your turn),
4. flies the emergency mission at **2× speed** with the live risk map: take-off, AUTO, the fire blocks
   the corridor, re-plans in GUIDED, landing at the victims (about 1.5 minutes in total),
5. shows the benchmark results table and opens the result graphs.

If the simulator isn't running within 3 minutes, or anything goes wrong, it **automatically runs the
offline demo instead**, so the presentation never gets stuck.
**`RUN_PRESENTATION_OFFLINE.bat`** skips Mission Planner completely.

You can run it again straight away; there's no need to restart the simulation. If the drone is still
landing it waits, and the new mission starts from wherever the drone landed.

**Tips for the day**
- Do the first run (installation) at home, so on the day nothing needs downloading.
- About 2 minutes before your turn: open Mission Planner, click SIMULATION → Multirotor and wait until
  the drone is on the map. Then the one click starts flying almost immediately.
- To change the scenario, open `presentation.py` and edit the settings at the top
  (`SCENARIO`, `RHO`, `SPEEDUP`).

---

## Step-by-step: how to start everything (Windows)

### Step 0: one-time setup
1. Install **Python 3.11 or 3.12** from <https://www.python.org/downloads/>.
   On the first installer screen, **tick "Add python.exe to PATH"**.
2. Extract this folder to
   `C:\Rushi\CollegeSyllabus\3rd sem\Softskills\DroneEmergencyRouteFinder`
3. Open that folder and **double-click `1_INSTALL.bat`**.
   It creates a private Python environment (`.venv`), installs `numpy`, `matplotlib`, `pymavlink`,
   and runs the self-tests. You should see four lines starting with `PASS`.

### Step 1: offline demo (no Mission Planner needed)
Double-click **`2_OFFLINE_DEMO.bat`**.
A window opens with the live risk map: white = safe, dark red = fire, orange = smoke, grey = collapsed
building, hatched = no-fly zone. The blue line is the planned route. The fire grows, and when it reaches
the route the drone re-plans. The console prints every re-plan and, at the end, the result
(mission value M, flight time and so on). Close the window to finish.

Two more ready-made demos:
- **`5_CORRIDOR_BLOCKAGE_DEMO.bat`**: a new fire suddenly appears across the direct path.
- **`6_RISK_BLIND_A_STAR_DEMO.bat`**: plain A* with ρ = 0 ignores risk and flies into the fire. Compare it with the demo above.

### Step 2: fly the simulated drone in Mission Planner
1. Open **Mission Planner**.
2. Click the **SIMULATION** tab (top menu) and click the **Multirotor** picture.
   - The first time, it downloads the simulator, so you need internet.
   - Wait until the drone appears on the map and the top right shows **connected**.
3. Go to the **DATA** (Flight Data) screen so you can watch the map.
4. Double-click **`3_FLY_IN_MISSION_PLANNER.bat`**. The script then:
   1. connects on TCP 5762 (Mission Planner itself keeps 5760),
   2. uploads the collapsed buildings and no-fly zones as **exclusion geofences**,
   3. waits for the autopilot's pre-arm checks (**about 30 s**, which is normal),
   4. **arms** and **takes off** to 30 m in GUIDED mode,
   5. uploads the planned route as a **mission** and flies it in **AUTO** mode,
   6. spreads the fire in real time. When the fire reaches the route, it **re-plans** with
      Risk-Weighted D* Lite, switches to **GUIDED** and sends the new waypoints,
   7. **lands** at the victims' location and saves the results in `results/`.
5. Watch three things at once:
   - Mission Planner: the drone flying, its track and the mode changing AUTO → GUIDED → LAND,
   - the live risk-map window,
   - the console log.

**To see the mission and fences inside Mission Planner:** go to **PLAN**, click **Read WPs** to show the
uploaded waypoints, and switch the plan type to **Fence** and read it to show the geofences.
The exact button names differ slightly between Mission Planner versions.

**To fly again:** just run the .bat again. The new mission starts from wherever the drone landed.
To go back to the original home, restart the Multirotor simulation.

Options (add after the .bat name in a Command Prompt, or run the Python file directly):
```
3_FLY_IN_MISSION_PLANNER.bat --regime corridor_blockage --seed 3 --rho 2
3_FLY_IN_MISSION_PLANNER.bat --planner astar --rho 0        (risk-blind baseline)
3_FLY_IN_MISSION_PLANNER.bat --no-plot                      (no risk-map window)
3_FLY_IN_MISSION_PLANNER.bat --speedup 2                    (simulation 2x faster)
3_FLY_IN_MISSION_PLANNER.bat --connect tcp:127.0.0.1:5763   (if port 5762 is busy)
```

### Step 3: benchmarks (the numbers for the Final Review)
Double-click **`4_RUN_BENCHMARKS.bat`**. It runs 3 scenarios × 5 risk weights × 3 planners × 20 seeds,
which is 900 simulated missions and takes a few minutes. Results go to `results/`:
- `benchmark_runs.csv`: one row per run
- `benchmark_summary.csv`: mean and standard deviation per scenario / planner / ρ
- `plot_mission_score.png`, `plot_success_rate.png`, `plot_replan_time.png`

Quick check: `4_RUN_BENCHMARKS.bat --seeds 5`

---

## What each part does (matches the synopsis and slides)

| Synopsis / slide | File |
|---|---|
| Disaster scenario set-up, 3 regimes, seeded (Objective 1) | `route_finder/world.py` |
| Risk grid R(x) = max(R_fire, R_smoke, R_collapse, R_nfz) (Objective 2) | `World.risk()` in `world.py` |
| Risk-Weighted D* Lite, step cost = length × e^(ρ·R) (Objective 3) | `route_finder/planners/dstar_lite.py` |
| A* baseline (ρ = 0 is risk-blind) | `route_finder/planners/astar.py` |
| RRT* baseline | `route_finder/planners/rrt_star.py` |
| Line-of-sight pruning to a few waypoints | `prune()` in `route_finder/planners/common.py` |
| Perception → Cognition → Operation loop, re-routing | `route_finder/runner.py` |
| Mission Planner / ArduPilot SITL over MAVLink: mission, AUTO, GUIDED, geofences (Objective 4) | `route_finder/drones.py` (`MavDrone`) |
| Mission value M(t) = max(0, 1 − (t/T)²) and the six metrics | `route_finder/metrics.py`, `runner.py` |
| Live risk map | `route_finder/viz.py` |
| Benchmarks and plots (Chapter 5) | `run_benchmarks.py` |
| All settings (grid 50×50 × 10 m, altitude 30 m, speed 8 m/s, ρ values, ...) | `route_finder/config.py` |
| Figures used in the synopsis and slides | `tools/make_report_figures.py`, `docs/figures/` |
| Synopsis PDF and presentation | `docs/` |

### How the fire is simulated
Mission Planner cannot simulate fire, so the fire lives in `world.py`:
- each fire is a circle that grows `growth_ms` metres per second,
- **inside** the circle, risk is 1.0 (fire core: a drone that enters is lost),
- **around** it is a 60 m smoke ring, where risk fades from 0.6 to 0,
- collapsed buildings and no-fly zones are impassable,
- the risk is rounded to 5 % steps, like a real hazard map,
- the scenarios are placed on the map around the drone's home position (Mission Planner's simulated
  home), base at the south-west corner and victims 608 m to the north-east.

### How re-routing works
Every 0.5 s (in the flight) or 1 s (in the benchmarks), the runner:
1. reads the drone position,
2. updates the fire and R(x), and tells the planner which cells changed,
3. checks the rest of the route. If it crosses a blocked cell, or its risk rose by more than 0.10,
   it re-plans **from the drone's current cell**. D* Lite repairs only the affected part; A* and RRT*
   start over,
4. prunes the new route to a few GPS waypoints and sends them (GUIDED mode).

---

## Results from our test runs (in `docs/sample_results/`)

**Benchmarks**: 900 runs, 20 seeds each. Mean mission score M:

| Scenario | Planner | ρ=0 | 0.5 | 1 | 2 | 5 |
|---|---|---|---|---|---|---|
| static clutter | Risk-Weighted D* Lite | 0.26 | 0.50 | 0.64 | **0.69** | 0.68 |
| spreading fire | Risk-Weighted D* Lite | 0.15 | 0.26 | 0.53 | **0.70** | 0.67 |
| corridor blockage | Risk-Weighted D* Lite | 0.00 | 0.00 | 0.65 | **0.67** | 0.64 |
| spreading fire | A* | 0.15 | 0.26 | 0.57 | 0.70 | 0.64 |
| spreading fire | RRT* | 0.14 | 0.46 | 0.61 | 0.62 | 0.59 |

- **Hypothesis confirmed:** mission score is highest at a moderate ρ (= 2) and falls at ρ = 5.
  Risk-blind planning (ρ = 0) mostly flies into the fire.
- **Re-planning time** (mean, ρ > 0): D* Lite 6.7 ms, A* 1.5 ms, RRT* 267 ms. All are well under the
  100 ms target except RRT*. On this small 50 × 50 grid a fresh A* search is already very fast, so
  D* Lite's advantage over A* shows only when few cells change (for example 0.3 ms vs 1.3 ms when only
  22 cells changed). Its advantage grows on larger maps. D* Lite is about 40× faster than RRT*, and
  finds shorter routes with a higher mission score than RRT*.

**Flights on the real ArduPilot simulator** (Copter 4.5 SITL, the same software Mission Planner runs):
- corridor blockage, ρ = 2: reached the victims in 92.6 s, M = 0.63, 3 re-plans, peak risk 0.30
- spreading fire, seed 2, ρ = 2: reached the victims in 86.5 s, M = 0.68, 2 re-plans, never entered smoke

These flights were tested by connecting directly to ArduPilot SITL on Linux. On your laptop the same
script connects to the SITL that Mission Planner starts.

---

## Troubleshooting
| Problem | Fix |
|---|---|
| `python is not recognized` | Re-install Python and tick **Add python.exe to PATH**. |
| Script stops at `Connecting to tcp:127.0.0.1:5762` | The simulation is not running. Start SIMULATION → Multirotor first and wait for "connected". |
| Windows Firewall pop-up | Click **Allow**; it only needs local access. |
| `Arm: ...` messages for a while | Normal: the autopilot waits for GPS and the attitude estimate (about 30 s). |
| `Could not arm the drone` | Restart the simulation in Mission Planner and run again. |
| Port 5762 already in use | Use `--connect tcp:127.0.0.1:5763`. |
| Risk-map window says "Not responding" | Leave it alone; it updates while the drone flies. |
| Drone does not take off | Make sure nothing else (for example a running Mission Planner mission) is controlling it, then restart the simulation. |

## Run the tests
```
.venv\Scripts\python tests\test_planners.py
```
The tests check that D* Lite finds routes as good as A*, that a D* Lite **repair** equals a fresh
search, that the risk-aware route avoids fire, and that RRT* finds a route.

## References
See the synopsis (`docs/`), references [1]–[13]. Key ones: Koenig & Likhachev, "D* Lite", AAAI 2002;
Hart, Nilsson & Raphael, A*, 1968; Karaman & Frazzoli, RRT*, IJRR 2011; Zervakis & Panagiotopoulos,
FLARE, *Automation* 2026; ArduPilot Mission Planner SITL documentation.
