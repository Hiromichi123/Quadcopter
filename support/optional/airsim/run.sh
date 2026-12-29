#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../../../../.."
exec sudo docker compose exec -T sim /entry bash -c 'export PYTHONPATH="/artifacts/airsim:$PYTHONPATH"; exec python3 support/optional/airsim/bridge.py "$1"' _ "${1:-tasks/airsim_2025.json}"
