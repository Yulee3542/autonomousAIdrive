#!/usr/bin/env bash
# Obstacle-avoidance watch: two obstacles in the outer lane on the bottom
# straight; sample the car's WORLD (x,y) finely so we can see it swerve to the
# inner lane (y -> ~-2.29) around them and return to the outer lane (y ~ -2.71).
#   bash /workspace/sim/scripts/mission_watch.sh [samples] [period_s]
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml
N="${1:-18}"; P="${2:-1.5}"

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
echo "obstacles in OUTER lane at x=0.8 and x=1.8 (y=-2.72). lane centers: outer=-2.71 inner=-2.29"

ros2 run av_perception lane_detector    --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
ros2 run av_perception obstacle_detector --ros-args --params-file "$PF" >/tmp/od.log 2>&1 &
ros2 run av_perception lane_follow       --ros-args --params-file "$PF" >/tmp/lf.log 2>&1 &
sleep 2

for i in $(seq 1 "$N"); do
  line=$(gz model -m av_car -p 2>/dev/null | grep -A1 'XYZ' | tail -1)
  xy=$(echo "$line" | tr -d '[]' | awk '{printf "x=%6.2f  y=%6.2f", $1, $2}')
  lane="OUTER"
  yv=$(echo "$line" | tr -d '[]' | awk '{print $2}')
  [ -n "$yv" ] && awk -v y="$yv" 'BEGIN{exit !(y > -2.55)}' && lane="<<< INNER (avoiding)"
  printf "  %s   %s\n" "$xy" "$lane"
  sleep "$P"
done

pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "mission_watch done"
