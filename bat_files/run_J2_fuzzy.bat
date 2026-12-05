@echo off
title Accident J2 - VMS Fuzzy (Closed-Loop)
cd /d "%~dp0.."
set TWIN_LOC=J2
start "MQTT Service (Fuzzy)" cmd /c python broker/mqtt_service.py --controller fuzzy --auto-stop
timeout /t 2 /nobreak >nul
python scenarios/accident_vms_fuzzy.py
python evaluation/plot_charts.py
pause
