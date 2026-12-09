@echo off
title Python Water Tank Digital Twin Engine
cd /d "%~dp0"
echo Starting Mass-Balance Digital Twin Engine (5 Hz MQTT)...
"%~dp0.venv\Scripts\python.exe" "%~dp0digital_twin_engine.py"
pause
