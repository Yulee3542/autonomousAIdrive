#!/usr/bin/env bash
# Start lane detection + lane-follow control inside the running sim container.
# Run AFTER `scripts/run.sh gui` (or `scripts/run.sh`) is up, in a second terminal.
#   scripts/autonomy.sh            # detect + follow (car drives itself)
#   scripts/autonomy.sh false      # detector only (no driving)
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE="$REPO/docker/compose.yaml"
FOLLOW="${1:-true}"
docker compose -f "$COMPOSE" exec sim bash -lc "
  source /opt/ros/jazzy/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  ros2 launch av_perception lane_follow.launch.py follow:=$FOLLOW
"
