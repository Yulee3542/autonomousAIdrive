#!/usr/bin/env bash
# Launch the digital twin. Headless by default (no GPU/display on the dev box).
#   scripts/run.sh            # headless server + bridge (use rviz/gz gui on your laptop)
#   scripts/run.sh gui        # try the Gazebo GUI (needs a working X display)
set -euo pipefail
# Resolve repo root from the script's own location, so it works from any cwd.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE="$REPO/docker/compose.yaml"
cd "$REPO"

MODE="${1:-headless}"

if [ "$MODE" = "gui" ]; then
  GUI=true
  WRAP=""
  : "${DISPLAY:=:0}"; export DISPLAY
  echo "==> GUI mode on DISPLAY=$DISPLAY (run this from your desktop terminal)"
  # Allow the container to talk to the (XWayland) X server.
  command -v xhost >/dev/null 2>&1 && xhost +local:root >/dev/null 2>&1 || true
else
  GUI=false
  # xvfb gives the sensor render pipeline an offscreen GL context when headless.
  WRAP="xvfb-run -a -s '-screen 0 1280x720x24'"
fi

docker compose -f "$COMPOSE" run --rm sim bash -lc "
  source /opt/ros/jazzy/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  $WRAP ros2 launch av_bringup sim.launch.py gui:=$GUI
"
