@echo off
cd /d "%~dp0"
start "" "http://localhost:8000"
py tracker_bridge.py --port COM5 --control 8000
pause
