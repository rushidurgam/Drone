@echo off
cd /d "%~dp0"
echo === Offline demo: a new fire suddenly blocks the corridor ===
.venv\Scripts\python run_offline_demo.py --regime corridor_blockage --seed 1 --rho 2
pause
