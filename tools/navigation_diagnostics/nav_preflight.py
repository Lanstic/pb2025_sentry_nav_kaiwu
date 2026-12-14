"""Read-only release checks. Never initialise ROS, open devices, or run launch actions."""
import importlib
import json
import os
from pathlib import Path
import runpy
import shutil
import sys
from xml.etree import ElementTree

import yaml
from ament_index_python.packages import get_package_prefix
from launch import LaunchContext
from launch.actions import SetLaunchConfiguration


def require(value, detail):
    if not value:
        raise RuntimeError(detail)


def config(share):
    params = share / 'config/reality'
    launch = runpy.run_path(str(share / 'launch/rm_navigation_reality_launch.py'))
    ctx = LaunchContext()
    ctx.launch_configurations.update(mppi_profile='chassis', slam='True', use_mppi='True',
                                     namespace='', params_file=str(params/'nav2_params.yaml'))
    # Only materialise the lazy YAML merge. No nodes or launch service.
    actions = launch['select_mppi_params'](ctx, params)
    for action in actions:
        if isinstance(action, SetLaunchConfiguration):
            action.execute(ctx)
    merged = yaml.safe_load(Path(ctx.launch_configurations['params_file']).read_text())
    lio = merged['point_lio']['ros__parameters']
    require(lio['init_map_size'] == 4000 and
            not lio['odometry']['publish_odometry_without_downsample'] and
            not lio['pcd_save']['pcd_save_en'] and lio['publish']['scan_publish_en'] and
            not any(lio['mapping']['extrinsic_T']), 'Point-LIO 配置不匹配')
    lidar = merged['livox_ros_driver2']['ros__parameters']
    mount = Path(lidar['user_config_path'].replace('$(find-pkg-share pb2025_nav_bringup)', str(share)))
    ext = json.loads(mount.read_text())['lidar_configs'][0]['extrinsic_parameter']
    require([ext[k] for k in ('x','y','z','roll','pitch','yaw')] == [0,150,420,0,60,90]
            and lidar['publish_freq'] == 20., '雷达安装位置或发布频率不匹配')
    controller = merged['controller_server']['ros__parameters']
    follow = controller['FollowPath']
    require(follow['inner_plugin'] == 'nav2_mppi_controller::MPPIController'
            and follow['plugin'] == 'goal_approach_controller::GoalApproachController'
            and follow['vx_max'] == follow['vy_max'] == .30
            and controller['general_goal_checker']['xy_goal_tolerance'] == .035,
            'MPPI 或到点配置不匹配')
    planner = merged['planner_server']['ros__parameters']['GridBased']
    grid = merged['global_costmap']['global_costmap']['ros__parameters']
    require(planner['plugin'] == 'goal_approach_controller::ExactGoalPlanner'
            and not planner['allow_unknown'] and grid['track_unknown_space']
            and grid['static_layer']['map_topic'] == '<robot_namespace>/global_grid_input'
            and grid['origin_x'] == grid['origin_y'] == -2.5, '全局地图配置不匹配')
    validate_pipeline(merged)
    launch['livox_environment']()
    return mount


def validate_pipeline(merged):
    transform = merged['fake_vel_transform']['ros__parameters']
    require(transform['chassis_frame'] == 'base_footprint'
            and transform['chassis_joint_topic'] == 'serial/gimbal_joint_state'
            and transform['chassis_yaw_joint'] == 'gimbal_yaw_odom_joint',
            '缺少关节 TF 配置')
    require(transform['input_cmd_vel_topic'] == 'cmd_vel_controller'
            and transform['output_cmd_vel_topic'] == '/cmd_vel_raw'
            and transform['init_spin_speed'] == 0. and not transform['always_spin'],
            '速度话题或默认自转配置不匹配')
    slam = merged['slam_toolbox']['ros__parameters']
    scan = merged['pointcloud_to_laserscan']['ros__parameters']
    require(slam['mode'] == 'mapping' and slam['scan_topic'] == 'obstacle_scan'
            and slam['base_frame'] == scan['target_frame'] == 'base_footprint'
            and slam['odom_frame'] == 'odom' and slam['map_frame'] == 'map'
            and scan['min_height'] == -.35 and scan['max_height'] == 1.5,
            'SLAM 或扫描投影配置不匹配')


def main():
    root = Path(os.environ['NAV_RELEASE'])
    tools = Path(os.environ['NAV_TOOLS'])
    for name in ('ros2', 'fuser', 'ss', 'setsid', 'flock', 'timeout', 'nohup'):
        require(shutil.which(name), '缺失工具 ' + name)
    for name in ('rclpy', 'tf2_ros', 'numpy', 'sensor_msgs.msg', 'nav_msgs.msg',
                 'nav2_msgs.srv', 'lifecycle_msgs.srv', 'sentry_robot_comm.imu_frame_rotator'):
        importlib.import_module(name)
    ElementTree.parse(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
    for name in ('pointcloud_self_filter.py', 'chassis_drive.py', 'navigation_diagnostics/nav_health.py'):
        path = tools/name
        require(path.is_file(), '缺失脚本 ' + name)
        compile(path.read_bytes(), str(path), 'exec')
    packages = ('pb2025_nav_bringup', 'fake_vel_transform', 'goal_approach_controller',
                'loam_interface', 'sensor_scan_generation')
    for package in packages:
        require(Path(get_package_prefix(package)) == root/'install'/package,
                '工作区优先级错误 ' + package)
    for package in ('nav2_mppi_controller', 'nav2_theta_star_planner', 'pb_nav2_plugins',
                    'nav2_costmap_2d', 'nav2_behaviors', 'nav2_bt_navigator'):
        get_package_prefix(package)
    executables = {
        'pb2025_nav_bringup': 'grid_margin.py', 'loam_interface': 'loam_interface_node',
        'fake_vel_transform': 'fake_vel_transform_node',
        'sensor_scan_generation': 'sensor_scan_generation_node',
        'sentry_robot_comm': 'imu_frame_rotator', 'point_lio': 'pointlio_mapping',
        'pointcloud_to_laserscan': 'pointcloud_to_laserscan_node',
        'livox_ros_driver2': 'livox_ros_driver2_node', 'slam_toolbox': 'sync_slam_toolbox_node',
        'standard_robot_pp_ros2': 'standard_robot_pp_ros2_node',
        'nav2_controller': 'controller_server', 'nav2_planner': 'planner_server',
        'nav2_smoother': 'smoother_server', 'nav2_behaviors': 'behavior_server',
        'nav2_bt_navigator': 'bt_navigator', 'nav2_waypoint_follower': 'waypoint_follower',
        'nav2_velocity_smoother': 'velocity_smoother', 'nav2_lifecycle_manager': 'lifecycle_manager',
        'nav2_map_server': 'map_saver_server', 'tf2_ros': 'static_transform_publisher',
    }
    for package, exe in executables.items():
        path = Path(get_package_prefix(package))/'lib'/package/exe
        require(path.is_file() and os.access(path, os.X_OK), '缺少可执行文件 ' + str(path))
    plugin = root/'install/goal_approach_controller/lib/libgoal_approach_controller.so'
    require(plugin.is_file(), '缺失导航插件')
    share = root/'install/pb2025_nav_bringup/share/pb2025_nav_bringup'
    for item in ('launch/rm_navigation_reality_launch.py', 'launch/slam_launch.py',
                 'launch/navigation_launch.py', 'config/reality/nav2_params.yaml',
                 'config/reality/mppi_chassis.yaml', 'config/reality/mid360_user_config.json'):
        require((root/'src/pb2025_nav_bringup'/item).read_bytes() == (share/item).read_bytes(),
                '源码和安装文件不一致，请重新构建 ' + item)
    print('离线预检通过，未启动节点。雷达配置', config(share))


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        sys.exit(f'导航预检失败，{error}')
