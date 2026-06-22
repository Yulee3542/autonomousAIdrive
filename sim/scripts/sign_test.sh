#!/usr/bin/env bash
# Determine the sign of /lane/road_pos vs lateral offset, and /lane/heading_error
# on a straight. Car pinned at three lateral poses on the bottom straight.
#   bash /workspace/sim/scripts/sign_test.sh
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml

pkill -9 -f av_perception 2>/dev/null
sleep 2
set_pose() {
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: 0.0, w: 1.0}" >/dev/null
}
set_pose obs1 0.0 20.0 0.0
set_pose obs2 2.0 20.0 0.0
ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1 &
ZPID=$!
ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
sleep 2

read_pos() {  # median-ish read of road_pos over a few samples
  for k in 1 2 3 4 5; do
    set_pose av_car -0.5 "$1" 0.06; sleep 0.25
    timeout 1.2 ros2 topic echo --once /lane/road_pos 2>/dev/null | awk '/data:/{print $2}'
  done
}

echo "== car toward OUTER edge  (y=-2.85, i.e. to the car's RIGHT) =="; read_pos -2.85
echo "== car at outer-lane CENTER (y=-2.7125) =="; read_pos -2.7125
echo "== car toward INNER edge  (y=-2.57) =="; read_pos -2.57
echo "== car at INNER-lane CENTER (y=-2.2875, passing lane) =="; read_pos -2.2875
echo "== car at inner-solid edge (y=-2.10) =="; read_pos -2.10

kill "$ZPID" 2>/dev/null
pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "sign_test done"
