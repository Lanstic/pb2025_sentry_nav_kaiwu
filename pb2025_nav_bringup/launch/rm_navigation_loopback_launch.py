# Licensed under the Apache License, Version 2.0

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("pb2025_nav_bringup"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    params_file = LaunchConfiguration("params_file")
    map_yaml = LaunchConfiguration("map")
    wall_time = {"use_sim_time": False}

    map_server = LifecycleNode(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        namespace="",
        parameters=[wall_time, {"yaml_filename": map_yaml}],
        output="screen",
    )

    simulator = Node(
        package="nav2_loopback_sim",
        executable="loopback_simulator",
        name="loopback_simulator",
        parameters=[params_file, wall_time],
        remappings=[("odom", "odometry")],
        output="screen",
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_share / "launch" / "navigation_launch.py")),
        launch_arguments={
            "params_file": params_file,
            "autostart": "true",
            "use_sim_time": "false",
            "use_composition": "False",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map", default_value=str(bringup_share / "map/simulation/rmuc_2025.yaml")
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=str(bringup_share / "config/simulation/loopback_nav2_params.yaml"),
            ),
            SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
            RegisterEventHandler(
                OnStateTransition(
                    target_lifecycle_node=map_server,
                    goal_state="active",
                    entities=[simulator, navigation],
                    handle_once=True,
                )
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="loopback_scan_tf",
                arguments=["--frame-id", "base_footprint", "--child-frame-id", "base_scan"],
            ),
            map_server,
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map",
                parameters=[wall_time, {"autostart": True, "node_names": ["map_server"]}],
                output="screen",
            ),
        ]
    )
