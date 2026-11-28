@echo off
cd /d "%~dp0"
echo === Step 1: installing the project (needs internet, only once) ===
python --version >nul 2>&1
if errorlevel 1 (
  echo Python was not found. Install Python 3.11 or 3.12 from https://www.python.org/downloads/
  echo and TICK "Add python.exe to PATH" during installation, then run this file again.
  pause
  exit /b 1
)
python -m venv .venv
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\python -m pip install -r requirements.txt
echo.
echo === Running self-tests ===
.venv\Scripts\python tests\test_planners.py
echo.
echo Installation finished. Next: double-click 2_OFFLINE_DEMO.bat
pause
