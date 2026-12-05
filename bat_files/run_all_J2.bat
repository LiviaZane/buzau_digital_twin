@echo off
title Digital Twin - Run All Scenarios (Case B: J2 Shockwave)
cd /d "%~dp0.."
set TWIN_LOC=J2

echo [1/6] Running Free Traffic Baseline...
python scenarios/free_traffic.py

echo [2/6] Running Accident J2 - No VMS...
python scenarios/accident_no_vms.py

echo [3/6] Running Accident J2 - Auto Reroute (Waze Official Routes)...
python scenarios/accident_auto_reroute.py

echo [4/6] Running Accident J2 - VMS Fuzzy (Closed-Loop)...
start "MQTT Service (Fuzzy)" cmd /c python broker/mqtt_service.py --controller fuzzy --auto-stop
timeout /t 2 /nobreak >nul
python scenarios/accident_vms_fuzzy.py

echo [5/6] Running Accident J2 - VMS Threshold...
start "MQTT Service (Threshold)" cmd /c python broker/mqtt_service.py --controller threshold --auto-stop
timeout /t 2 /nobreak >nul
python scenarios/accident_vms_threshold.py

echo [6/6] Running Accident J2 - VMS Always On...
start "MQTT Service (Always On)" cmd /c python broker/mqtt_service.py --controller always_on --auto-stop
timeout /t 2 /nobreak >nul
python scenarios/accident_vms_always_on.py

echo Generating Master Summary CSV & Charts (including MFD Hysteresis)...
python evaluation/plot_charts.py
pause
