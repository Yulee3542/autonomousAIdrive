#!/usr/bin/env bash
# Lane-following only (no obstacles): reset car, park obstacles away, run
# lane_detector + lane_follow, log the trajectory.  Run inside the container:
#   bash /workspace/sim/scripts/lane_test.sh [seconds]
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml
SECS="${1:-35}"

pkill -9 -f av_perception 2>/dev/null
sleep 2
set_pose() {
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: 0.0, w: 1.0}" >/dev/null
}
echo "== reset: car at outer-lane start, obstacles parked away =="
set_pose obs1 0.0 20.0 0.0
set_pose obs2 2.0 20.0 0.0
# stop the car first (the drive plugin latches the last cmd_vel from a prior run,
# which would otherwise drag the car off the reset pose during the settle sleep)
timeout 1.5 ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1
set_pose av_car -0.5 -2.7125 0.06
sleep 1
echo -n "car pose: "; gz model -m av_car -p 2>/dev/null | grep -A1 'XYZ' | tail -1

echo "== starting lane_detector + lane_follow =="
ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
ros2 run av_perception lane_follow   --ros-args --params-file "$PF" >/tmp/lf.log 2>&1 &
sleep 2

echo "== logging ${SECS}s =="
python3 /workspace/sim/scripts/trajectory.py "$SECS"

echo "== final car pose (world) =="; gz model -m av_car -p 2>/dev/null | grep -A2 'XYZ' | head -3
pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "lane_test done"
