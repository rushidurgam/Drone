@echo off
cd /d "%~dp0"
title Drone Emergency Route Finder - Offline presentation
if not exist ".venv\Scripts\python.exe" call 1_INSTALL.bat
.venv\Scripts\python presentation.py --offline
pause
