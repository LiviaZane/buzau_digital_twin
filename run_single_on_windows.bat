@echo off
setlocal enabledelayedexpansion
if exist .env (
    for /f "usebackq tokens=1,2 delims==" %%a in (".env") do (
        if not "%%a"=="" if not "%%a:~0,1%"=="#" set "%%a=%%b"
    )
)
if "%TRAFFIC_REGIME%"=="" set TRAFFIC_REGIME=low
if not exist "reports\%TRAFFIC_REGIME%\figures" mkdir "reports\%TRAFFIC_REGIME%\figures"
docker compose down --remove-orphans
docker compose up --abort-on-container-exit --exit-code-from physical_twin broker digital_twin physical_twin
docker compose down --remove-orphans
docker compose run --rm --no-deps -e TRAFFIC_REGIME=%TRAFFIC_REGIME% digital_twin python3 /app/evaluation/generate_plots.py
endlocal

