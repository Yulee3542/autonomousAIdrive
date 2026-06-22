"""Start lane detection + lane-follow control (run alongside the sim).

  ros2 launch av_perception lane_follow.launch.py
  ros2 launch av_perception lane_follow.launch.py follow:=false   # detector only
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("av_perception"), "config", "lane.yaml")
    follow = LaunchConfiguration("follow")

    detector = Node(
        package="av_perception", executable="lane_detector", name="lane_detector",
        output="screen", parameters=[cfg, {"use_sim_time": True}],
    )
    obstacles = Node(
        package="av_perception", executable="obstacle_detector", name="obstacle_detector",
        output="screen", parameters=[cfg, {"use_sim_time": True}],
    )
    controller = Node(
        package="av_perception", executable="lane_follow", name="lane_follow",
        output="screen", parameters=[cfg, {"use_sim_time": True}],
        condition=IfCondition(follow),
    )
    return LaunchDescription([
        DeclareLaunchArgument("follow", default_value="true"),
        detector,
        obstacles,
        controller,
    ])
