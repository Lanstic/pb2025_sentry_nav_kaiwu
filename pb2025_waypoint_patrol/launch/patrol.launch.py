import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("pb2025_waypoint_patrol")
    default_wp = os.path.join(pkg_share, "config", "waypoints_example.csv")

    return LaunchDescription([
        DeclareLaunchArgument("waypoint_file", default_value=default_wp),
        DeclareLaunchArgument("loop", default_value="true"),
        DeclareLaunchArgument("dwell_time", default_value="0.0"),
        DeclareLaunchArgument("goal_timeout", default_value="60.0"),
        DeclareLaunchArgument("reached_radius", default_value="0.35"),
        DeclareLaunchArgument("retry", default_value="1"),
        DeclareLaunchArgument("autostart", default_value="false"),
        Node(
            package="pb2025_waypoint_patrol",
            executable="waypoint_patrol",
            name="waypoint_patrol",
            output="screen",
            parameters=[{
                "waypoint_file": LaunchConfiguration("waypoint_file"),
                "loop": LaunchConfiguration("loop"),
                "dwell_time": LaunchConfiguration("dwell_time"),
                "goal_timeout": LaunchConfiguration("goal_timeout"),
                "reached_radius": LaunchConfiguration("reached_radius"),
                "retry": LaunchConfiguration("retry"),
                "autostart": LaunchConfiguration("autostart"),
            }],
        ),
    ])
