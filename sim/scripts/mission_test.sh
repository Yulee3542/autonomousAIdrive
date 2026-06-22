#!/usr/bin/env bash
# Clean obstacle-avoidance test: reset car + obstacles, run perception+control as
# child processes, log the trajectory, then tear the nodes down. Run INSIDE the
# container:  bash /workspace/sim/scripts/mission_test.sh [seconds]
# no `set -u`: ROS setup.bash references unset vars
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml
SECS="${1:-22}"

echo "== killing any existing av nodes =="
pkill -9 -f av_perception 2>/dev/null
sleep 2

set_pose() {  # name x y yaw_w
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: 0.0, w: 1.0}" >/dev/null
}

echo "== resetting car + obstacles =="
# stop first: the drive plugin latches the last cmd_vel from a prior run, which
# would otherwise drag the car off the reset pose during the settle sleep.
timeout 1.5 ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1
set_pose av_car -0.5 -2.7125 0.06
set_pose obs1 0.8 -2.72 0.0
set_pose obs2 1.8 -2.72 0.0
sleep 1
echo -n "car pose: "; gz model -m av_car -p 2>/dev/null | grep -A1 'XYZ' | tail -1

echo "== starting nodes (single instance each) =="
ros2 run av_perception lane_detector    --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
ros2 run av_perception obstacle_detector --ros-args --params-file "$PF" >/tmp/od.log 2>&1 &
ros2 run av_perception lane_follow       --ros-args --params-file "$PF" >/tmp/lf.log 2>&1 &
sleep 2

echo "== logging ${SECS}s =="
python3 /workspace/sim/scripts/trajectory.py "$SECS"

echo "== tearing down nodes =="
pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "done"
