#!/usr/bin/env bash
# Lane-detection calibration: pin the car at outer-lane center facing +x on the
# bottom straight, zero the drive command (defeat the latched cmd_vel), move the
# obstacles out of view, then read steady road_pos/heading/detected.
#   bash /workspace/sim/scripts/calib.sh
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
# obstacles parked far away so they don't enter the camera/lidar
set_pose obs1 0.0 20.0 0.0
set_pose obs2 2.0 20.0 0.0

# hold the car still: zero cmd_vel publisher in the background
ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1 &
ZPID=$!

ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
sleep 2

echo "=== road_pos / heading / detected at outer-lane center (x=-0.5, y=-2.7125) ==="
for i in $(seq 1 8); do
  set_pose av_car -0.5 -2.7125 0.06
  sleep 0.4
  rp=$(timeout 1.5 ros2 topic echo --once /lane/road_pos      2>/dev/null | awk '/data:/{print $2}')
  hd=$(timeout 1.5 ros2 topic echo --once /lane/heading_error 2>/dev/null | awk '/data:/{print $2}')
  dt=$(timeout 1.5 ros2 topic echo --once /lane/detected      2>/dev/null | awk '/data:/{print $2}')
  echo "  [$i] road_pos=$rp heading=$hd detected=$dt"
done

set_pose av_car -0.5 -2.7125 0.06
sleep 0.4
python3 /workspace/sim/scripts/capture_camera.py /workspace/calib_cam.png   /camera/image     2>&1 | tail -1
python3 /workspace/sim/scripts/capture_camera.py /workspace/calib_debug.png /lane/debug_image 2>&1 | tail -1

kill "$ZPID" 2>/dev/null
pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "calib done"
