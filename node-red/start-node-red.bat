@echo off
title Node-RED Digital Twin Dashboard (E: Drive Standalone)
cd /d "%~dp0"
echo Starting standalone Node-RED on http://localhost:1880 ...
echo Dashboard 2.0 URL: http://localhost:1880/dashboard
node "%~dp0node_modules\node-red\red.js" --userDir "%~dp0data"
pause
