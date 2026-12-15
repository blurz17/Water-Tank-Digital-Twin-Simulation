@echo off
title Python Water Tank Digital Twin Dashboard (http://localhost:8050)
cd /d "%~dp0"
echo Starting Python Digital Twin Studio on http://localhost:8050 ...
"%~dp0..\python-twin\.venv\Scripts\python.exe" "%~dp0app.py"
pause
