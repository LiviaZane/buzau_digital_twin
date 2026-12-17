#!/usr/bin/env bash
set -e
if [ -f .env ]; then export $(grep -v '^#' .env | xargs); fi
TRAFFIC_REGIME=${TRAFFIC_REGIME:-low}
mkdir -p "reports/${TRAFFIC_REGIME}/figures"
docker compose down --remove-orphans
docker compose up --abort-on-container-exit --exit-code-from physical_twin broker digital_twin physical_twin
docker compose down --remove-orphans
docker compose run --rm --no-deps -e TRAFFIC_REGIME="${TRAFFIC_REGIME}" digital_twin python3 /app/evaluation/generate_plots.py

