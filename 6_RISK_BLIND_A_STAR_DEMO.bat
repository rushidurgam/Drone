@echo off
cd /d "%~dp0"
echo === Offline demo: risk-blind A* (rho = 0) flies straight into the fire ===
.venv\Scripts\python run_offline_demo.py --planner astar --rho 0
pause
