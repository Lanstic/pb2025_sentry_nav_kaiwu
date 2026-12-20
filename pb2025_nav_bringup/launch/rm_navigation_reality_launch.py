# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AllSubstitution, EqualsSubstitution, IfElseSubstitution, LaunchConfiguration, TextSubstitution,
)
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def livox_environment():
    """Use the SDK built by build_livox_sdk_isolated.sh for this driver only."""
    folder = os.environ.get("LIVOX_ISOLATED_LIB_DIR")
    if not folder:
        return {}
    directory = Path(folder).expanduser().resolve()
    sdk = directory / "liblivox_lidar_sdk_shared.so"
    if not sdk.is_file():
        raise FileNotFoundError(sdk)
    inherited = os.environ.get("LD_LIBRARY_PATH")
    return {"LD_LIBRARY_PATH": str(directory) + (os.pathsep + inherited if inherited else "")}


def select_mppi_params(context, config_dir):
    profile = LaunchConfiguration("mppi_profile").perform(context)
    profile_path = config_dir / {
        "trial": "mppi_trial.yaml",
        "chassis": "mppi_chassis.yaml",
    }[profile]
    source = Path(LaunchConfiguration("params_file").perform(context))
    params = yaml.safe_load(source.read_text())
    overrides = yaml.safe_load(profile_path.read_text())
    for node, configuration in overrides.items():
        params[node]["ros__parameters"].update(configuration["ros__parameters"])

    if profile == "chassis":
        # Theta* allow_unknown defaults to true; never route through unknown
        # cells in either SLAM or prior-map localization mode.
        params["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] = False

    pad_slam = profile == "chassis" and IfCondition(LaunchConfiguration("slam")).evaluate(context)
    if pad_slam:
        # Never route through the unobserved border. Keep the original SLAM map
        # for saving and for the rolling local costmap.
        grid = params["global_costmap"]["global_costmap"]["ros__parameters"]
        grid["static_layer"]["map_topic"] = "<robot_namespace>/global_grid_input"
        grid["track_unknown_space"] = True
        # Before the first /map, cover the SLAM start pose with unknown cells.
        grid.update(width=5, height=5, origin_x=-2.5, origin_y=-2.5)

    temporary = TemporaryDirectory(prefix="pb2025-mppi-")
    merged = Path(temporary.name) / "nav2_params.yaml"
    merged.write_text(yaml.safe_dump(params, sort_keys=False))

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda _event, _ctx: temporary.cleanup())),
        SetLaunchConfiguration("params_file", str(merged)),
    ]
    if profile == "chassis":
        scan_params = params["sensor_scan_generation"]["ros__parameters"]
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="lidar_mount_tf",
                arguments=[
                    "--frame-id", scan_params["robot_base_frame"],
                    "--child-frame-id", scan_params["lidar_frame"],
                ],
            )
        )
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="lidar_physical_tf",
                arguments=[
                    "--x", "0.0",
                    "--y", "0.15",
                    "--z", "0.42",
                    "--roll", "0.0",
                    "--pitch", "1.0471975512",
                    "--yaw", "1.5707963268",
                    "--frame-id", scan_params["robot_base_frame"],
                    "--child-frame-id", "livox_physical",
                ],
            )
        )
        # 27sentry_v2 CAD mount for the T100 (Agras) lidar: gimbal-aligned
        # ground-projected origin, rotated +45 deg about X.
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="t100_mount_tf",
                arguments=[
                    "--x", "-0.036123713595796",
                    "--y", "-0.14911038120197",
                    "--z", "0.32979172356305",
                    "--roll", "0.78539816339745",
                    # Static wall calibration 2026-12-20: +3.1848 deg pitch
                    # after the +45 deg roll (MID360S fixed reference).
                    "--pitch", "0.0555858891379824",
                    "--yaw", "0.0",
                    "--frame-id", scan_params["robot_base_frame"],
                    "--child-frame-id", "t100_link",
                ],
            )
        )
    if pad_slam:
        actions.append(Node(
            package="pb2025_nav_bringup",
            executable="grid_margin.py",
            namespace=LaunchConfiguration("namespace"),
            output="screen",
        ))
    return actions


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="rmul_2024",
        description="Select world: 'rmul_2024' or 'rmuc_2024' (map file share the same name as the this parameter)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "reality", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "reality", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_use_mppi_cmd = DeclareLaunchArgument(
        "use_mppi",
        default_value="False",
        choices=["True", "False", "true", "false"],
        description="Use the MPPI controller and the terminal approach speed limit",
    )
    declare_mppi_profile_cmd = DeclareLaunchArgument(
        "mppi_profile",
        default_value="trial",
        choices=["trial", "chassis"],
        description="MPPI profile. Chassis uses the serial encoder and publishes the lidar mount TF",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        # On Humble the shared container can crash during lifecycle teardown.
        # Preserve explicit overrides and leave the other profiles unchanged.
        default_value=IfElseSubstitution(
            AllSubstitution(
                slam, LaunchConfiguration("use_mppi"),
                EqualsSubstitution(LaunchConfiguration("mppi_profile"), "chassis"),
            ),
            if_value="False", else_value="True",
        ),
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="False",
        description="Whether to start the robot state publisher",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_imu_rotator_cmd = DeclareLaunchArgument(
        "use_imu_rotator",
        default_value="True",
        description="Rotate Livox IMU into the base frame before point_lio",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    # Create our own temporary YAML files that include substitutions

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    start_robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "robot_state_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    start_livox_ros_driver2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        additional_env=livox_environment(),
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
        }.items(),
    )

    imu_rotator_node = Node(
        # Same ImuFrameRotator class with cooperative SIGINT handling.
        package="pb2025_nav_bringup",
        executable="imu_frame_rotator",
        name="imu_frame_rotator",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_imu_rotator")),
    )

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        condition=IfCondition(LaunchConfiguration("use_joy_teleop")),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_mppi_cmd)
    ld.add_action(declare_mppi_profile_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(
        DeclareLaunchArgument(
            "use_joy_teleop", default_value="True", description="Start joystick teleoperation"
        )
    )
    ld.add_action(declare_use_imu_rotator_cmd)
    ld.add_action(declare_use_respawn_cmd)

    ld.add_action(
        OpaqueFunction(
            function=select_mppi_params,
            args=[Path(bringup_dir) / "config" / "reality"],
            condition=IfCondition(LaunchConfiguration("use_mppi")),
        )
    )

    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_cmd)
    ld.add_action(imu_rotator_node)
    ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)

    return ld
