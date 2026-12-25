import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'region_file',
            default_value=os.path.expanduser('~/maps/slam_20261219-151100/region.yaml')),
        DeclareLaunchArgument(
            'waypoint_file',
            default_value=os.path.expanduser('~/maps/slam_20261219-151100/sim_test.csv')),
        DeclareLaunchArgument('bt_xml', default_value=''),
        DeclareLaunchArgument('groot_port', default_value='5555'),
        DeclareLaunchArgument('default_wait_sec', default_value='2.0'),
        DeclareLaunchArgument('require_referee', default_value='true'),
        DeclareLaunchArgument('tick_hz', default_value='20.0'),
        DeclareLaunchArgument('spin_region', default_value='gain_region'),
        DeclareLaunchArgument('spin_region_wait_sec', default_value='5.0'),
        Node(
            package='sentry_decision',
            executable='sentry_decision_node',
            name='sentry_decision',
            output='screen',
            parameters=[{
                'region_file': LaunchConfiguration('region_file'),
                'waypoint_file': LaunchConfiguration('waypoint_file'),
                'bt_xml': LaunchConfiguration('bt_xml'),
                'groot_port': LaunchConfiguration('groot_port'),
                'default_wait_sec': LaunchConfiguration('default_wait_sec'),
                'require_referee': LaunchConfiguration('require_referee'),
                'tick_hz': LaunchConfiguration('tick_hz'),
                'spin_region': LaunchConfiguration('spin_region'),
                'spin_region_wait_sec': LaunchConfiguration('spin_region_wait_sec'),
            }],
        ),
    ])
