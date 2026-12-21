@echo off
REM PLATOON-X controller campaign window (double-click to start)
cd /d "%~dp0"
python laptop\campaign_gui.py
if errorlevel 1 pause
