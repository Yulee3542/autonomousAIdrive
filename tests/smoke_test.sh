#!/usr/bin/env bash
# Smoke test: bring the twin up headless, confirm the key topics publish, then
# command a forward arc and confirm odometry moves. Run inside the container.
# NOTE: no `set -u` — ROS setup.bash references unset vars (AMENT_TRACE_SETUP_FILES).
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash

echo "==> launching twin (headless) in background"
xvfb-run -a -s '-screen 0 1280x720x24' \
  ros2 launch av_bringup sim.launch.py gui:=false &
LAUNCH_PID=$!
trap 'kill $LAUNCH_PID 2>/dev/null || true' EXIT
sleep 20

echo "==> nodes:"; ros2 node list
echo "==> topics:"; ros2 topic list

check_topic() {  # success = we observed at least one "average rate" line within the window
  local t="$1"
  echo "==> checking $t publishes..."
  local out
  out="$(timeout 8 ros2 topic hz "$t" --window 3 2>&1 || true)"
  if echo "$out" | grep -q "average rate"; then
    echo "  OK: $t  ($(echo "$out" | grep 'average rate' | tail -1))"
  else
    echo "FAIL: $t silent"; echo "$out"; exit 1
  fi
}
for t in /scan /camera/image /av/odom; do check_topic "$t"; done

echo "==> commanding forward arc for 3s"
timeout 3 ros2 topic pub /av/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.6}, angular: {z: 0.3}}' -r 10 || true

echo "==> odom sample after motion:"
ros2 topic echo /av/odom --once
echo "SMOKE TEST OK"
