#!/usr/bin/env bash
# 12 s reproduction run from the start pose with full signal logging.
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml
pkill -9 -f av_perception 2>/dev/null; sleep 1
pose() {
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: $5, w: $6}" >/dev/null
}
pose obs1 0.0 20.0 0.0 0.0 1.0
pose obs2 2.0 20.0 0.0 0.0 1.0
timeout 3 ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
pose av_car -0.5 -2.7575 0.06 0.0 1.0
sleep 1
python3 /workspace/sim/scripts/judge.py --laps 1 --timeout 60 --csv /tmp/repro_trace.csv >/tmp/repro_judge.log 2>&1 &
JPID=$!
ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
ros2 run av_perception lane_follow   --ros-args --params-file "$PF" >/tmp/lf.log 2>&1 &
python3 /workspace/sim/scripts/sig_log.py "${1:-12}" > /tmp/sig.csv
pkill -9 -f av_perception 2>/dev/null
kill $JPID 2>/dev/null; pkill -f "judge.py" 2>/dev/null
timeout 3 ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
echo done
