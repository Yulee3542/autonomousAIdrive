#!/usr/bin/env bash
# Keyboard teleop into the sim car (run in a second container shell while the
# twin is up). Remaps the standard teleop onto the Ackermann cmd topic.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE="$REPO/docker/compose.yaml"
docker compose -f "$COMPOSE" exec sim bash -lc "
  source /opt/ros/jazzy/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/av/cmd_vel
"
