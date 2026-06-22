#!/usr/bin/env bash
# Read obstacle_detector outputs with an obstacle dead ahead in the outer lane.
#   bash /workspace/sim/scripts/obs_probe.sh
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
timeout 1.5 ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1
set_pose av_car -0.5 -2.7125 0.06
set_pose obs1 0.8 -2.72 0.0
set_pose obs2 1.8 -2.72 0.0
sleep 1
ros2 run av_perception obstacle_detector --ros-args --params-file "$PF" >/tmp/od.log 2>&1 &
sleep 3
for i in 1 2 3 4 5; do
  set_pose av_car -0.5 -2.7125 0.06; sleep 0.3
  oa=$(timeout 1.2 ros2 topic echo --once /obstacle/ahead     2>/dev/null | awk '/data:/{print $2}')
  od=$(timeout 1.2 ros2 topic echo --once /obstacle/distance   2>/dev/null | awk '/data:/{print $2}')
  ov=$(timeout 1.2 ros2 topic echo --once /obstacle/avoid_dir  2>/dev/null | awk '/data:/{print $2}')
  echo "  [$i] ahead=$oa distance=$od avoid_dir=$ov  (want avoid_dir=+1 = LEFT/inner)"
done
pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "obs_probe done"
