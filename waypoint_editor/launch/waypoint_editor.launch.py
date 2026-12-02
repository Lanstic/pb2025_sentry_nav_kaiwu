"""Standalone demo: open RViz with the waypoint editor panel/tool pre-loaded.

The map server / sample map from upstream is intentionally not started here: this
robot runs SLAM, so the editor is meant to be used on top of the running nav2 stack.
For a patrol run use ``pb2025_waypoint_patrol`` which reads the CSV saved here.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("waypoint_editor")
    rviz_config = os.path.join(pkg, "rviz", "rviz_waypoint_editor.rviz")
    return LaunchDescription([
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", rviz_config]),
    ])
