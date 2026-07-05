#!/usr/bin/env bash
# Time-trial regression test: 2 CCW laps in the outer lane, judged against the
# rulebook (lap timer + b1/b2/b3 penalties) on ground-truth poses.
# Run inside the container:
#   bash /workspace/sim/scripts/time_trial.sh [laps] [timeout_s]
# Extra controller params via TT_EXTRA_ARGS, e.g. a deliberate violation run:
#   TT_EXTRA_ARGS="-p target_pos:=-0.7" bash /workspace/sim/scripts/time_trial.sh
# Exit code: 0 = PASS (laps done, 0 penalties, in time), 1 = FAIL.
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
PF=/workspace/ros2_ws/src/av_perception/config/lane.yaml
LAPS="${1:-2}"; LIMIT="${2:-240}"

pkill -9 -f av_perception 2>/dev/null
sleep 2
set_pose() {
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: 0.0, w: 1.0}" >/dev/null
}
echo "== reset: car at outer-lane start, obstacles parked away =="
set_pose obs1 8.0 8.0 0.0
set_pose obs2 8.0 9.0 0.0
set_pose obs3 8.0 10.0 0.0
car_xy() {
  gz model -m av_car -p 2>/dev/null | grep -A1 'XYZ' | tail -1 \
    | tr -d '[]' | awk '{printf "%.2f %.2f", $1, $2}'
}
# Stop the car, teleport it to the start, and VERIFY it stays put: the drive
# plugin latches the last cmd_vel from a prior run and will drag the car off
# the reset pose if the zero-cmd burst didn't land before the teleport.
for i in 1 2 3; do
  timeout 3 ros2 topic pub -r 20 /av/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1
  set_pose av_car -0.6613 -6.8096 0.06  # 2026-07-05: matches av_bringup/sim.launch.py's
                                        # corrected SPAWN (real outer-lane-center after
                                        # the ROAD_W/LANE_W fix -- was still the old lane's
                                        # half-width, d=0.205 instead of 0.425)
  sleep 1
  P1=$(car_xy); sleep 1; P2=$(car_xy)
  [ -n "$P1" ] && [ "$P1" = "$P2" ] && break
  echo "   (car still moving after reset: $P1 -> $P2; retrying)"
done
echo "car parked at: ${P2:-unknown}"

echo "== pre-flight: ground-truth pose stream =="
if ! timeout 8 gz topic -e -t /world/track/dynamic_pose/info -n 1 >/dev/null 2>&1; then
  echo "ERROR: /world/track/dynamic_pose/info is silent -- is the sim running?" >&2
  exit 1
fi

# Arm the judge BEFORE the controller moves the car, so it sees the parked
# pose behind the start line (u<0) and the first crossing starts the timer.
echo "== judging: $LAPS lap(s), ${LIMIT}s limit =="
python3 /workspace/sim/scripts/judge.py --laps "$LAPS" --timeout "$LIMIT" \
  --csv /tmp/judge_trace.csv &
JUDGE=$!
sleep 2

# Controller: path_tracker (odom pure-pursuit reference, default -- clean laps)
# or the camera stack (TT_CONTROLLER=camera, for perception-pipeline testing).
if [ "${TT_CONTROLLER:-path}" = "camera" ]; then
  echo "== starting lane_detector + lane_follow (camera) =="
  ros2 run av_perception lane_detector --ros-args --params-file "$PF" >/tmp/ld.log 2>&1 &
  ros2 run av_perception lane_follow   --ros-args --params-file "$PF" $TT_EXTRA_ARGS >/tmp/lf.log 2>&1 &
else
  echo "== starting path_tracker (odom pure-pursuit) =="
  ros2 run av_perception path_tracker  --ros-args --params-file "$PF" $TT_EXTRA_ARGS >/tmp/pt.log 2>&1 &
fi

wait $JUDGE
RC=$?

pkill -9 -f av_perception 2>/dev/null
sleep 1
echo "time_trial done (exit $RC)"
exit $RC
