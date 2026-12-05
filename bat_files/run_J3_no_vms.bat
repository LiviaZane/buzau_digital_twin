@echo off
title Accident J3 - No VMS
cd /d "%~dp0.."
set TWIN_LOC=J3
python scenarios/accident_no_vms.py
python evaluation/plot_charts.py
pause
