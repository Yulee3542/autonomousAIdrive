#!/usr/bin/env bash
# Pin the car at a given world pose and save camera + lane debug frames.
#   bash /workspace/sim/scripts/shot_at.sh <x> <y> <yaw_rad> <tag>
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml
X="$1"; Y="$2"; YAW="$3"; TAG="${4:-shot}"

pkill -9 -f av_perception 2>/dev/null
sleep 2
# quaternion for yaw about z
QZ=$(python3 -c "import math;print(math.sin($YAW/2))")
QW=$(python3 -c "import math;print(math.cos($YAW/2))")
gz service -s /world/track/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 3000 --req "name: \"av_car\", position: {x: $X, y: $Y, z: 0.06}, orientation: {z: $QZ, w: $QW}" >/dev/null
gz service -s /world/track/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 3000 --req "name: \"obs1\", position: {x: 0.0, y: 20.0, z: 0.0}, orientation: {z: 0.0, w: 1.0}" >/dev/null
gz service -s /world/track/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 3000 --req "name: \"obs2\", position: {x: 2.0, y: 20.0, z: 0.0}, orientation: {z: 0.0, w: 1.0}" >/dev/null
ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1 &
ZPID=$!
ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
sleep 3
rp=$(timeout 1.5 ros2 topic echo --once /lane/road_pos 2>/dev/null | awk '/data:/{print $2}')
dt=$(timeout 1.5 ros2 topic echo --once /lane/detected 2>/dev/null | awk '/data:/{print $2}')
echo "pose=($X,$Y,yaw=$YAW)  road_pos=$rp detected=$dt"
python3 /workspace/sim/scripts/capture_camera.py "/workspace/${TAG}_cam.png"   /camera/image     2>&1 | tail -1
python3 /workspace/sim/scripts/capture_camera.py "/workspace/${TAG}_debug.png" /lane/debug_image 2>&1 | tail -1
kill "$ZPID" 2>/dev/null
pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "shot done"
