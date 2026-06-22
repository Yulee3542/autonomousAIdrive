#!/usr/bin/env bash
# Build the container image and the ROS 2 workspace inside it.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE="$REPO/docker/compose.yaml"
cd "$REPO"

echo "==> Generating track world from spec dimensions"
python3 sim/scripts/gen_track.py

echo "==> Building docker image (ros2 jazzy + gazebo harmonic)"
docker compose -f "$COMPOSE" build

echo "==> Building the ROS 2 workspace (colcon)"
docker compose -f "$COMPOSE" run --rm sim \
  bash -lc "cd /workspace/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install"

echo "==> Done. Launch with: scripts/run.sh"
