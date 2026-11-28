@echo off
cd /d "%~dp0"
title Drone Emergency Route Finder - Presentation
if not exist ".venv\Scripts\python.exe" (
  echo First run: installing the project, please wait...
  python -m venv .venv
  if errorlevel 1 goto nopython
  .venv\Scripts\python -m pip install -r requirements.txt
)
.venv\Scripts\python presentation.py %*
pause
exit /b
:nopython
echo Python was not found. Install Python 3.11 or 3.12 from https://www.python.org/downloads/
echo and tick "Add python.exe to PATH", then double-click this file again.
pause
