#!/usr/bin/env bash
# Calibrate edge_ref_px for the outer-edge lane detector: park the car at known
# track-frame offsets (d) and print the detector's road_pos at each. With
# u = (edge_ref_px - (R - cx)) / half_road, the true (R - cx) at each pose is
# edge_ref_px - u * half_road; set edge_ref_px to that value measured at the
# in-lane corridor midpoint (d = 0.2575) so u reads 0 there.
#   bash /workspace/sim/scripts/edge_calib.sh
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml

pkill -9 -f av_perception 2>/dev/null
sleep 2
pose() {  # name x y z qz qw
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

probe() {  # label x y qz qw
  pose av_car "$2" "$3" 0.06 "$4" "$5"
  sleep 1.5
  U=$(timeout 4 ros2 topic echo --once /lane/road_pos | grep data | awk '{print $2}')
  H=$(timeout 4 ros2 topic echo --once /lane/heading_error | grep data | awk '{print $2}')
  echo "$1: road_pos=$U heading=$H"
}

echo "== bottom straight, heading +x =="
probe "straight d=0.2575" -1.5 -2.7575 0.0 1.0
probe "straight d=0.1575" -1.5 -2.6575 0.0 1.0
probe "straight d=0.3575" -1.5 -2.8575 0.0 1.0
echo "== right semicircle apex (a=0), heading +y =="
probe "curve    d=0.2575" 5.7575 0.0 0.7071 0.7071
probe "curve    d=0.1575" 5.6575 0.0 0.7071 0.7071
echo "== curve entry (a=-60deg), heading tangent =="
# a=-60deg: pos = center(3,0) + r*(cos(-60),sin(-60)); tangent yaw = a+90 = 30deg
probe "entry    d=0.2575" 4.3788 -2.3881 0.2588 0.9659

kill $ZPID $DPID 2>/dev/null
pkill -9 -f av_perception 2>/dev/null
