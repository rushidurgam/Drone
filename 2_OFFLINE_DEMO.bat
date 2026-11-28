@echo off
cd /d "%~dp0"
echo === Offline demo: fire spreads, drone re-routes (no Mission Planner needed) ===
.venv\Scripts\python run_offline_demo.py %*
pause
