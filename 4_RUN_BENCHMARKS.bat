@echo off
cd /d "%~dp0"
echo === Benchmarks: 3 scenarios x 5 risk weights x 3 planners x 20 seeds ===
echo This can take 10-30 minutes. Results go to the results folder.
.venv\Scripts\python run_benchmarks.py %*
pause
