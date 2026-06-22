#!/usr/bin/env bash
# Traffic-light control for the signal mission (rules 4.7): raise ONE lamp glow
# disk into the gantry housing and park the others underground. The judge/human
# starts on RED, then flips to GREEN after an arbitrary hold.
#   bash /workspace/sim/scripts/tl_set.sh <red|yellow|green|off>
# Lamp x,y come from gen_track.py (sim/worlds/track.sdf tl_* models); z is the
# only thing toggled: TL_Z=0.62 = lit in the housing, -1.0 = parked off.
set -e
WHICH="${1:?usage: tl_set.sh <red|yellow|green|off>}"

# name  x        y        (matches the tl_* model poses in track.sdf)
declare -A LX=( [red]=0.5085 [yellow]=0.6183 [green]=0.7282 )
declare -A LY=( [red]=6.8461 [yellow]=6.8403 [green]=6.8345 )
ON_Z=0.62
OFF_Z=-1.0

raise() {  # name z
  gz service -s /world/track/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"tl_$1\", position: {x: ${LX[$1]}, y: ${LY[$1]}, z: $2}, orientation: {w: 1.0}" >/dev/null
}

for c in red yellow green; do raise "$c" "$OFF_Z"; done
if [ "$WHICH" != "off" ]; then
  raise "$WHICH" "$ON_Z"
  echo "traffic light -> $WHICH"
else
  echo "traffic light -> off"
fi
