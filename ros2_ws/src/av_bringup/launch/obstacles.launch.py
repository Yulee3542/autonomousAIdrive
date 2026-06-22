"""Spawn the 3 obstacle cars into the running sim (obstacle-avoidance mission).

  ros2 launch av_bringup obstacles.launch.py

Spawns obs1/obs2/obs3 on the RIGHT side of the guitar track (the obstacle
section). sim/scripts/obstacle_case.sh then teleports them into one of the 9
rulebook draw layouts. The spawn poses below are case 1.
"""
import os
from launch import LaunchDescription
from launch_ros.actions import Node

REPO = os.environ.get("AV_REPO", "/workspace")
CAR = os.path.join(REPO, "sim", "models", "obstacle_car", "model.sdf")

# (name, x, y, yaw_deg) — case-1 layout; obstacle_case.sh moves them afterwards.
POSES = [
    ("obs1", 4.290, -2.062, 95.3),   # inner, fixed
    ("obs2", 4.129, -0.066, 94.3),   # inner candidate slot 0
    ("obs3", 4.171, 3.464, 100.6),   # outer candidate slot 0
]


def generate_launch_description():
    nodes = []
    for name, x, y, yaw in POSES:
        nodes.append(Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-name", name, "-file", CAR,
                       "-x", str(x), "-y", str(y), "-z", "0.0",
                       "-Y", str(yaw * 3.14159265 / 180.0)],
        ))
    return LaunchDescription(nodes)
