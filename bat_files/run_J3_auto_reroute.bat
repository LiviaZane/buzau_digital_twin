@echo off
title Accident J3 - Auto Reroute (Waze Official Routes)
cd /d "%~dp0.."
set TWIN_LOC=J3
python scenarios/accident_auto_reroute.py
python evaluation/plot_charts.py
pause
