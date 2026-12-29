#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../../../../.."
curl -fsS http://127.0.0.1:8080/health >/dev/null
exec sudo docker compose exec -T sim /entry bash -c 'export PYTHONPATH="$PWD/mission_planner:/artifacts/airsim:$PYTHONPATH"; exec python3 support/optional/airsim/bridge.py "$1" --agent' _ "${1:-tasks/airsim_agent/mission.json}"
