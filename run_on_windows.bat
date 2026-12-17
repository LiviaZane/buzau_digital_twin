@echo off
docker compose --profile batch build orchestrator
docker compose --profile batch run --rm orchestrator

