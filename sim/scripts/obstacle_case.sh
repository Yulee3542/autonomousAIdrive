#!/usr/bin/env bash
# Place the 3 obstacle cars per rules 4.6 on the RIGHT side of the guitar track
# (the obstacle section between the bottom start line and the top crosswalk;
# travel is CCW/northbound here). obs1 is fixed in lane 1 (inner); obs2 has 3
# candidate spots in the inner lane, obs3 has 3 in the outer lane -> 9 draw
# cases. Run inside the container AFTER obstacles.launch.py has spawned them:
#   bash /workspace/sim/scripts/obstacle_case.sh <1-9|away>
# Case N: obs2 slot = (N-1)/3, obs3 slot = (N-1)%3.
# Poses come from sim/track/centerline.csv (see gen_track.py); refine to the
# official layout after the 8/3 practice draw.
set -e
CASE="${1:?usage: obstacle_case.sh <1-9|away>}"

# set_pose <name> <x> <y> <z> <qz> <qw>  (qz,qw = lane heading at that point)
set_pose() {
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {z: $5, w: $6}" >/dev/null
}

OBS1=(4.290 -2.062 0.739 0.674)              # inner, fixed (s=16.5)
OBS2_X=(4.129 4.050 3.955);  OBS2_Y=(-0.066 0.928 1.918)   # inner candidates
OBS2_QZ=(0.732 0.736 0.744); OBS2_QW=(0.681 0.677 0.668)
OBS3_X=(4.171 3.923 3.485);  OBS3_Y=(3.464 4.460 5.414)    # outer candidates
OBS3_QZ=(0.770 0.808 0.866); OBS3_QW=(0.638 0.589 0.500)

if [ "$CASE" = "away" ]; then
  set_pose obs1 8.0 8.0 0.0 0 1
  set_pose obs2 8.0 9.0 0.0 0 1
  set_pose obs3 8.0 10.0 0.0 0 1
  echo "obstacles parked away"
  exit 0
fi

I=$(( (CASE - 1) / 3 ))
J=$(( (CASE - 1) % 3 ))
set_pose obs1 "${OBS1[0]}" "${OBS1[1]}" 0.0 "${OBS1[2]}" "${OBS1[3]}"
set_pose obs2 "${OBS2_X[$I]}" "${OBS2_Y[$I]}" 0.0 "${OBS2_QZ[$I]}" "${OBS2_QW[$I]}"
set_pose obs3 "${OBS3_X[$J]}" "${OBS3_Y[$J]}" 0.0 "${OBS3_QZ[$J]}" "${OBS3_QW[$J]}"
echo "case $CASE: obs1 (inner fixed), obs2 inner slot $I, obs3 outer slot $J"
