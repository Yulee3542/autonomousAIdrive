"""Spawn the vertical-parking mission's static fixtures into the running sim.

  ros2 launch av_bringup parking_cars.launch.py

Spawns, for BOTH parking zones (only one gets drawn on competition day, but
both are populated here for dev/testing either way):
  - 2x parked_car flanking the MIDDLE slot (the target slot) of each zone --
    sized to the real av_car envelope (kinematic_single_track_parameters.md),
    not the undersized obstacle_car box used by the avoidance mission.
  - 1x park_out_line at the apron's open edge, where the car exits after
    backing into the target slot and pulling back out (rules §2.3/§4.8).

Zone geometry (ox, oy, slot_w, slot_l) mirrors sim/scripts/gen_track.py's
PARK_ZONES / build_parking exactly -- keep the two in sync if either changes.
"""
import os
from launch import LaunchDescription
from launch_ros.actions import Node

REPO = os.environ.get("AV_REPO", "/workspace")
PARKED_CAR = os.path.join(REPO, "sim", "models", "parked_car", "model.sdf")
OUT_LINE = os.path.join(REPO, "sim", "models", "park_out_line", "model.sdf")

PARK_ZONES = [(-0.6, 2.8), (-0.6, 0.6)]  # must match gen_track.py
SLOT_W, SLOT_L = 0.95, 1.50


def _spawn(name, model_file, x, y, yaw_rad=0.0):
    return Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-name", name, "-file", model_file,
                   "-x", str(x), "-y", str(y), "-z", "0.0",
                   "-Y", str(yaw_rad)],
    )


def generate_launch_description():
    nodes = []
    for zi, (ox, oy) in enumerate(PARK_ZONES):
        nodes.append(_spawn(f"parked_car_{zi}l", PARKED_CAR,
                            ox - SLOT_W, oy, 1.5707963))
        nodes.append(_spawn(f"parked_car_{zi}r", PARKED_CAR,
                            ox + SLOT_W, oy, 1.5707963))
        nodes.append(_spawn(f"park_out_{zi}", OUT_LINE,
                            ox, oy + SLOT_L / 2 + 0.05, 0.0))
    return LaunchDescription(nodes)
