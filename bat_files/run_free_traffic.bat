@echo off
title Free Traffic Baseline (Common for J2 and J3)
cd /d "%~dp0.."
python scenarios/free_traffic.py
python evaluation/plot_charts.py
pause
