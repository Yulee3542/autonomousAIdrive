#!/usr/bin/env bash
# Drive autonomously and sample the car's WORLD pose every few seconds, so we can
# see lap progress and detect any stall.  Run inside the container:
#   bash /workspace/sim/scripts/lap_watch.sh [samples] [period_s]
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml
N="${1:-30}"; P="${2:-4}"

pkill -9 -f av_perception 2>/dev/null
sleep 2
set_pose() {
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: 0.0, w: 1.0}" >/dev/null
}
set_pose obs1 0.0 20.0 0.0
set_pose obs2 2.0 20.0 0.0
timeout 1.5 ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1
set_pose av_car -0.5 -2.7125 0.06
sleep 1

ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
ros2 run av_perception lane_follow   --ros-args --params-file "$PF" >/tmp/lf.log 2>&1 &
sleep 2

prev=""
for i in $(seq 1 "$N"); do
  line=$(gz model -m av_car -p 2>/dev/null | grep -A1 'XYZ' | tail -1)
  xy=$(echo "$line" | tr -d '[]' | awk '{printf "%.2f %.2f", $1, $2}')
  t=$(( (i-1) * P ))
  flag=""
  [ "$xy" = "$prev" ] && flag="  <-- STALLED"
  printf "t=%3ds  world(x,y)= %s%s\n" "$t" "$xy" "$flag"
  prev="$xy"
  sleep "$P"
done

pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "lap_watch done"
