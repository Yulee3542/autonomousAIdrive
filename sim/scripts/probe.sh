#!/usr/bin/env bash
# Live diagnostic of perception/control topics. Run inside the container:
#   bash /workspace/sim/scripts/probe.sh
# As a file the shell cmdline is just this path, so pkill -f av_perception
# does NOT match (and kill) this script the way an inline `bash -lc` would.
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
set_pose av_car -0.5 -2.7125 0.06
set_pose obs1 0.8 -2.72 0.0
set_pose obs2 1.8 -2.72 0.0
sleep 1

echo "=== world models (gz) ==="
gz model --list 2>/dev/null || echo "(gz model --list failed)"
echo "=== av_car pose ==="; gz model -m av_car -p 2>/dev/null | grep -A2 XYZ | head -3
echo "=== obs1 pose ==="; gz model -m obs1 -p 2>/dev/null | grep -A2 XYZ | head -3
echo "=== obs2 pose ==="; gz model -m obs2 -p 2>/dev/null | grep -A2 XYZ | head -3

ros2 run av_perception lane_detector    --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
ros2 run av_perception obstacle_detector --ros-args --params-file "$PF" >/tmp/od.log 2>&1 &
sleep 4

echo "=== perception samples (5x) ==="
for i in 1 2 3 4 5; do
  rp=$(timeout 2 ros2 topic echo --once /lane/road_pos 2>/dev/null | awk '/data:/{print $2}')
  hd=$(timeout 2 ros2 topic echo --once /lane/heading_error 2>/dev/null | awk '/data:/{print $2}')
  det=$(timeout 2 ros2 topic echo --once /lane/detected 2>/dev/null | awk '/data:/{print $2}')
  oa=$(timeout 2 ros2 topic echo --once /obstacle/ahead 2>/dev/null | awk '/data:/{print $2}')
  od=$(timeout 2 ros2 topic echo --once /obstacle/distance 2>/dev/null | awk '/data:/{print $2}')
  ov=$(timeout 2 ros2 topic echo --once /obstacle/avoid_dir 2>/dev/null | awk '/data:/{print $2}')
  echo "  [$i] road_pos=$rp heading=$hd detected=$det | obs_ahead=$oa dist=$od avoid_dir=$ov"
done

echo "=== saving images ==="
python3 /workspace/sim/scripts/capture_camera.py /workspace/probe_cam.png   /camera/image      2>&1 | tail -1
python3 /workspace/sim/scripts/capture_camera.py /workspace/probe_debug.png /lane/debug_image  2>&1 | tail -1

pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "probe done"
