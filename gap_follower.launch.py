import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory("racing_gap_follower"), "config", "params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(
            package="racing_gap_follower",
            executable="gap_follower",
            name="gap_follower",
            output="screen",
            parameters=[cfg, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),
    ])
