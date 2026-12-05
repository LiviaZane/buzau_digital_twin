@echo off
title Accident J2 - No VMS
cd /d "%~dp0.."
set TWIN_LOC=J2
python scenarios/accident_no_vms.py
python evaluation/plot_charts.py
pause
