#!/bin/bash
set -e
cd "$HOME/ros2/quadcopter"
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -Bu support/optional/edge_h25/probe.py > "$HOME/quad-edge/logs/probes.jsonl"
