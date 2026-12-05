@echo off
title Accident J3 - VMS Always On
cd /d "%~dp0.."
set TWIN_LOC=J3
start "MQTT Service (Always On)" cmd /c python broker/mqtt_service.py --controller always_on --auto-stop
timeout /t 2 /nobreak >nul
python scenarios/accident_vms_always_on.py
python evaluation/plot_charts.py
pause
