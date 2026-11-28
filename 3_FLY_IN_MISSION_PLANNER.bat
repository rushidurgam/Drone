@echo off
cd /d "%~dp0"
echo === Flight in Mission Planner ===
echo Make sure Mission Planner is open with SIMULATION - Multirotor running and the drone visible on the map.
echo.
.venv\Scripts\python fly_mission_planner.py %*
pause
