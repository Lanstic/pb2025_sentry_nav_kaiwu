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

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def rviz_environment():
    """Keep the Humble Nav2 panel library mapped until RViz exits."""
    if os.environ.get("SENTRY_NAV_PIN_RVIZ_NAV2") != "1":
        return {}
    plugin = os.path.join(get_package_prefix("nav2_rviz_plugins"), "lib", "libnav2_rviz_plugins.so")
    if not os.path.isfile(plugin):
        raise FileNotFoundError(plugin)
    previous = os.environ.get("LD_PRELOAD")
    return {"LD_PRELOAD": plugin + (":" + previous if previous else "")}


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    rviz_config_file = LaunchConfiguration("rviz_config")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description=(
            "Top-level namespace. The value will be used to replace the "
            "<robot_namespace> keyword on the RViz config file."
        ),
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RViz config file to use",
    )

    # Launch rviz
    start_rviz_cmd = Node(
        package="rviz2",
        executable="rviz2",
        additional_env=rviz_environment(),
        namespace=namespace,
        arguments=["-d", rviz_config_file],
        output="screen",
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )

    # 注意：这里原本注册了「RViz 退出 -> Shutdown 整个 launch」的事件处理器，
    # 导致 RViz 崩溃或被手动关闭时，把 driver / point_lio / nav2 一起带走
    # （实车表现为 driver、pointlio、container 同时消失，仿真侧 probe_launch_exit.py 已复现该机制）。
    # 现在 RViz 单独退出只影响可视化自身。

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_rviz_config_file_cmd)

    # Add any conditioned actions
    ld.add_action(start_rviz_cmd)

    return ld
