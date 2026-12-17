#!/usr/bin/env bash
set -e
docker compose --profile batch build orchestrator
docker compose --profile batch run --rm orchestrator

