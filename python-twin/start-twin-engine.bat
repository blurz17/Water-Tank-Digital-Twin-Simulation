@echo off
title Python Water Tank Digital Twin Engine + Dashboard (http://localhost:8050)
cd /d "%~dp0"
echo Starting Unified Digital Twin Engine + Python Web Dashboard (http://localhost:8050) ...
"%~dp0.venv\Scripts\python.exe" "%~dp0..\python-dashboard\app.py"
pause
