#!/usr/bin/env bash
# Park the car at a given pose and print the detector's signals there.
#   bash probe_at.sh <x> <y> <qz> <qw> [label]
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml

pkill -9 -f av_perception 2>/dev/null
sleep 1
pose() {
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: $5, w: $6}" >/dev/null
}
pose obs1 0.0 20.0 0.0 0.0 1.0
pose obs2 2.0 20.0 0.0 0.0 1.0
ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1 &
ZPID=$!
ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
DPID=$!
sleep 3
pose av_car "$1" "$2" 0.06 "$3" "$4"
sleep 1.5
U=$(timeout 4 ros2 topic echo --once /lane/road_pos | grep data | awk '{print $2}')
H=$(timeout 4 ros2 topic echo --once /lane/heading_error | grep data | awk '{print $2}')
echo "${5:-probe} @($1,$2): road_pos=$U heading=$H"
python3 /workspace/sim/scripts/capture_camera.py /workspace/frames/probe.png /lane/debug_image >/dev/null 2>&1
kill $ZPID $DPID 2>/dev/null
pkill -9 -f av_perception 2>/dev/null
