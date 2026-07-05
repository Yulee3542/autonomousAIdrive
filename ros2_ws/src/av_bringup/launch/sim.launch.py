"""Bring up the Gazebo Harmonic digital twin + ros_gz bridge.

  ros2 launch av_bringup sim.launch.py            # headless (default on dev box)
  ros2 launch av_bringup sim.launch.py gui:=true  # with the Gazebo GUI
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Repo is mounted at /workspace in the container; allow overrides via env.
REPO = os.environ.get("AV_REPO", "/workspace")
WORLD = os.path.join(REPO, "sim", "worlds", "track.sdf")
CAR = os.path.join(REPO, "sim", "models", "av_car", "model.sdf")
MODELS = os.path.join(REPO, "sim", "models")

# Spawn pose: outer lane (lane 2) on the bottom straight, just behind the start
# line (arc length s~8.0 on the reconstructed guitar centreline; start line at
# s=8.93, travel +x so yaw 0). See sim/track/centerline.csv.
# 2026-07-05: recomputed after the ROAD_W fix (850mm was per-lane, not total --
# LANE_W went 0.425->0.85). The old (-0.65,-6.59) was only d=0.205 from the
# centreline (checked against judge.py's own "armed d=+0.205" log), i.e. still
# the OLD lane's half-width, not this one's -- every camera-lane-keeping
# calibration anchored on this pose was quietly targeting the wrong
# equilibrium. New position = nearest centreline point to the old spawn,
# offset outward by the real HALF_LANE=0.425.
SPAWN = ["-x", "-0.6613", "-y", "-6.8096", "-z", "0.05", "-Y", "-0.0312"]


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")
    bridge_cfg = os.path.join(get_package_share_directory("av_bringup"), "config", "bridge.yaml")

    set_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        MODELS + ":" + os.path.join(REPO, "sim", "worlds")
        + (":" + os.environ["GZ_SIM_RESOURCE_PATH"] if "GZ_SIM_RESOURCE_PATH" in os.environ else ""),
    )

    # Run server and GUI as SEPARATE processes (Gazebo's recommended pattern).
    # The integrated `gz sim -r world` can come up paused/unstepped; splitting it
    # keeps the server (-s -r) authoritative for physics + sensors, with the GUI
    # (-g) as a pure viewer that attaches to it.
    gz_server_headless = ExecuteProcess(
        cmd=["gz", "sim", "-v", "3", "-r", "-s", "--headless-rendering", world],
        output="screen", condition=UnlessCondition(gui),
    )
    gz_server_vis = ExecuteProcess(
        cmd=["gz", "sim", "-v", "3", "-r", "-s", world],
        output="screen", condition=IfCondition(gui),
    )
    gz_gui_client = ExecuteProcess(
        cmd=["gz", "sim", "-v", "3", "-g"],
        output="screen", condition=IfCondition(gui),
    )

    spawn = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-name", "av_car", "-file", CAR] + SPAWN,
    )

    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        parameters=[{"config_file": bridge_cfg, "use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("world", default_value=WORLD),
        set_resource_path,
        gz_server_headless,
        gz_server_vis,
        gz_gui_client,
        spawn,
        bridge,
    ])
