@echo off
title Accident J3 - VMS Threshold
cd /d "%~dp0.."
set TWIN_LOC=J3
start "MQTT Service (Threshold)" cmd /c python broker/mqtt_service.py --controller threshold --auto-stop
timeout /t 2 /nobreak >nul
python scenarios/accident_vms_threshold.py
python evaluation/plot_charts.py
pause
