"""Read-only release checks. Never initialise ROS, open devices, or run launch actions."""
import argparse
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


def validate_map_files(map_yaml, prior_pcd):
    require(map_yaml and Path(map_yaml).is_file(), '缺少栅格地图 YAML: ' + str(map_yaml))
    require(prior_pcd and Path(prior_pcd).is_file(), '缺少先验 PCD: ' + str(prior_pcd))
    map_path = Path(map_yaml).resolve()
    meta = yaml.safe_load(map_path.read_text())
    require(isinstance(meta, dict) and isinstance(meta.get('image'), str)
            and float(meta.get('resolution', 0)) > 0
            and isinstance(meta.get('origin'), list) and len(meta['origin']) >= 3,
            '栅格地图 YAML 格式无效')
    image = Path(meta['image'])
    if not image.is_absolute():
        image = map_path.parent / image
    require(image.is_file() and image.stat().st_size > 0, '缺少栅格地图图像: ' + str(image))
    pcd = Path(prior_pcd)
    require(pcd.stat().st_size > 1000, '先验 PCD 文件为空')
    with pcd.open('rb') as stream:
        header = stream.read(4096)
    require(header.startswith(b'# .PCD') and b'\nPOINTS ' in header and b'\nDATA ' in header,
            '先验 PCD 文件头无效')


def config(share, mode='slam'):
    params = share / 'config/reality'
    launch = runpy.run_path(str(share / 'launch/rm_navigation_reality_launch.py'))
    ctx = LaunchContext()
    ctx.launch_configurations.update(mppi_profile='chassis',
                                     slam='True' if mode == 'slam' else 'False',
                                     use_mppi='True', namespace='',
                                     params_file=str(params/'nav2_params.yaml'))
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
            and follow['vx_max'] == follow['vy_max'] == 1.8
            and follow['vx_min'] == follow['vy_min'] == -1.8
            and follow['time_steps'] == 30 and follow['batch_size'] == 600
            and controller['general_goal_checker']['xy_goal_tolerance'] == .15
            and controller['progress_checker']['plugin'] ==
            'goal_approach_controller::GoalBlockedProgressChecker'
            and controller['progress_checker']['required_movement_radius'] == .25
            and controller['progress_checker']['movement_time_allowance'] == 4.0
            and controller['progress_checker'].get('goal_blocked_topic') == '/goal_blocked'
            and follow.get('proactive_escape_cost') == 130.0
            and follow.get('proactive_escape_free_threshold') == 10.0
            and follow.get('proactive_escape_speed') == .8
            and follow.get('goal_occupied_cost') == 250.0
            and follow.get('global_costmap_topic') == 'global_costmap/costmap_raw'
            and follow.get('goal_blocked_topic') == '/goal_blocked'
            and follow.get('approach_distance') == .7
            and follow.get('approach_velocity') == .45
            and follow.get('approach_transition_distance') == .35,
            'MPPI 或到点配置不匹配')
    planner = merged['planner_server']['ros__parameters']['GridBased']
    grid = merged['global_costmap']['global_costmap']['ros__parameters']
    if mode == 'slam':
        require(planner['plugin'] == 'goal_approach_controller::ExactGoalPlanner'
                and planner.get('goal_occupied_cost') == 250.0
                and planner.get('allow_unknown') is False and grid['track_unknown_space']
                and grid['static_layer']['map_topic'] == '<robot_namespace>/global_grid_input'
                and grid['origin_x'] == grid['origin_y'] == -2.5, '全局地图配置不匹配')
    else:
        require(planner['plugin'] == 'goal_approach_controller::ExactGoalPlanner'
                and planner.get('goal_occupied_cost') == 250.0
                and planner.get('allow_unknown') is False and grid['track_unknown_space']
                and grid['static_layer'].get('map_subscribe_transient_local') is True
                and 'map_topic' not in grid['static_layer'], '先验地图全局地图配置不匹配')
    for name in ('local_costmap', 'global_costmap'):
        cm = merged[name][name]['ros__parameters']
        require(cm['robot_base_frame'] == 'gimbal_yaw_fake'
                and 'intensity_voxel_layer' in cm['plugins']
                and cm['inflation_layer']['inflation_radius'] == .35
                and cm['inflation_layer']['cost_scaling_factor'] == 3.0,
                '代价地图配置不匹配')
    require(merged['bt_navigator']['ros__parameters']['robot_base_frame'] == 'gimbal_yaw_fake'
            and merged['behavior_server']['ros__parameters']['robot_base_frame'] == 'gimbal_yaw_fake',
            '导航基准帧不匹配')
    local_cm = merged['local_costmap']['local_costmap']['ros__parameters']
    local_sources = local_cm['intensity_voxel_layer'].get('observation_sources', '')
    require('terrain_map' in local_sources.split()
            and 'near_obstacle_cloud' in local_sources.split(),
            '局部代价地图缺少近场障碍观测源 near_obstacle_cloud')
    behavior = merged['behavior_server']['ros__parameters']
    require(behavior['backup']['plugin'] == 'pb_nav2_behaviors/BackUpFreeSpace'
            and behavior.get('escape_free_threshold') == 10.0
            and behavior.get('escape_cost_weight') == 2.0
            and behavior.get('escape_lookahead') == 0.15
            and behavior.get('escape_goal_tolerance') == 0.05,
            '膨胀区逃逸配置不匹配')
    validate_pipeline(merged, mode)
    if mode == 'map':
        small = merged['small_gicp_relocalization']['ros__parameters']
        require(small['map_frame'] == 'map' and small['odom_frame'] == 'odom'
                and small['base_frame'] == 'base_footprint'
                and small['robot_base_frame'] == 'gimbal_yaw'
                and small['lidar_frame'] == 'front_mid360'
                and small['global_leaf_size'] > 0 and small['registered_leaf_size'] > 0
                and small['max_dist_sq'] > 0, 'small_gicp 配置不匹配')
        require(lio['prior_pcd']['enable'] is False,
                'Point-LIO prior_pcd 应由 small_gicp 负责，不应启用')
    launch['livox_environment']()
    return mount


def validate_pipeline(merged, mode='slam'):
    transform = merged['fake_vel_transform']['ros__parameters']
    require(transform['chassis_frame'] == 'base_footprint'
            and transform['chassis_joint_topic'] == 'serial/gimbal_joint_state'
            and transform['chassis_yaw_joint'] == 'gimbal_yaw_odom_joint',
            '缺少关节 TF 配置')
    smoother = merged['velocity_smoother']['ros__parameters']
    require(transform['input_cmd_vel_topic'] == 'cmd_vel_speed_limited'
            and transform['output_cmd_vel_topic'] == '/cmd_vel_raw'
            and transform['init_spin_speed'] == 0. and not transform['always_spin']
            and transform.get('base_frame_mode') in ('gimbal', 'world')
            and smoother['max_velocity'][:2] == [1.8, 1.8]
            and smoother['min_velocity'][:2] == [-1.8, -1.8],
            '速度话题、平滑器或默认自转配置不匹配')
    slam = merged['slam_toolbox']['ros__parameters']
    scan = merged['pointcloud_to_laserscan']['ros__parameters']
    require(slam['mode'] == 'mapping' and slam['scan_topic'] == 'obstacle_scan'
            and slam['base_frame'] == scan['target_frame'] == 'base_footprint'
            and slam['odom_frame'] == 'odom' and slam['map_frame'] == 'map'
            and scan['min_height'] == -.35 and scan['max_height'] == 1.5,
            'SLAM 或扫描投影配置不匹配')


def main(args=None):
    if args is None:
        args = parse_args()
    root = Path(os.environ['NAV_RELEASE'])
    tools = Path(os.environ['NAV_TOOLS'])
    for name in ('ros2', 'fuser', 'ss', 'setsid', 'flock', 'timeout', 'nohup'):
        require(shutil.which(name), '缺失工具 ' + name)
    for name in ('rclpy', 'tf2_ros', 'numpy', 'scipy.ndimage', 'sensor_msgs.msg',
                 'nav_msgs.msg', 'nav2_msgs.srv', 'lifecycle_msgs.srv'):
        importlib.import_module(name)
    ElementTree.parse(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
    require(hasattr(importlib.import_module('sentry_robot_comm.imu_frame_rotator'), 'ImuFrameRotator'),
            'IMU 旋转类不可用')
    for name in ('pointcloud_self_filter.py', 'chassis_drive.py', 'nav_relay.py', 'nav_sensor_spin.py',
                 'context_speed_limiter.py', 'near_obstacle_detector.py',
                 't100_cloud_adapter.py',
                 'navigation_diagnostics/nav_health.py', 'navigation_diagnostics/nav_processes.py'):
        path = tools/name
        require(path.is_file(), '缺失脚本 ' + name)
        compile(path.read_bytes(), str(path), 'exec')
    if args.dual_lidar:
        driver = Path(os.environ.get('SENTRY_T100_DRIVER_DIR',
                                     str(Path.home() / 't100_lidar_driver')))
        exe = driver / 'install/mid360_agras_ros/lib/mid360_agras_ros/mid360_agras_node'
        require(exe.is_file() and os.access(exe, os.X_OK),
                '缺少 T100 驱动可执行文件 ' + str(exe))
        require((driver / 'tools/mid360_fov.py').is_file(),
                '缺少 T100 全周/采样解锁工具 ' + str(driver / 'tools/mid360_fov.py'))
        require((tools / 't100_driver.sh').is_file(), '缺失 T100 启动脚本 t100_driver.sh')
        require(shutil.which('bash') is not None, '缺失 bash')
    policy_override = os.environ.get('SENTRY_NAV_SPEED_POLICY_FILE', '').strip()
    if policy_override:
        policy_path = Path(policy_override)
        if not policy_path.is_absolute():
            policy_path = tools / policy_path
        expected_max = None
    else:
        policy_name = ('speed_policy_dual_1p6.json' if args.dual_lidar
                       else 'speed_policy_1p8.json')
        policy_path = tools / policy_name
        expected_max = 1.6 if args.dual_lidar else 1.8
    require(policy_path.is_file(), '缺失速度策略文件 ' + policy_path.name)
    policy = json.loads(policy_path.read_text())
    policy_levels = policy.get('levels')
    q_values = policy.get('q_values')
    require(isinstance(policy.get('policy'), dict) and policy['policy']
            and isinstance(policy_levels, list) and len(policy_levels) >= 2
            and all(isinstance(v, (int, float)) and 0 <= v <= 1.8 + 1e-9
                    for v in policy_levels)
            and (expected_max is None or policy_levels[-1] == expected_max)
            and isinstance(policy.get('bins'), dict)
            and isinstance(q_values, dict) and q_values
            and set(q_values) == set(policy['policy'])
            and all(isinstance(row, list) and len(row) == len(policy_levels)
                    and all(isinstance(v, (int, float)) for v in row)
                    for row in q_values.values())
            and isinstance(policy.get('recovery'), dict)
            and isinstance(policy['recovery'].get('by_level'), dict)
            and policy['recovery']['by_level'],
            '速度策略文件无效')
    packages = ('pb2025_nav_bringup', 'fake_vel_transform', 'goal_approach_controller',
                'loam_interface', 'sensor_scan_generation')
    for package in packages:
        require(Path(get_package_prefix(package)) == root/'install'/package,
                '工作区优先级错误 ' + package)
    for package in ('nav2_mppi_controller', 'nav2_theta_star_planner', 'pb_nav2_plugins',
                    'terrain_analysis', 'terrain_analysis_ext',
                    'nav2_costmap_2d', 'nav2_behaviors', 'nav2_bt_navigator'):
        get_package_prefix(package)
    executables = {
        'pb2025_nav_bringup': 'grid_margin.py', 'loam_interface': 'loam_interface_node',
        'fake_vel_transform': 'fake_vel_transform_node',
        'sensor_scan_generation': 'sensor_scan_generation_node',
        'point_lio': 'pointlio_mapping',
        'pointcloud_to_laserscan': 'pointcloud_to_laserscan_node',
        'livox_ros_driver2': 'livox_ros_driver2_node', 'slam_toolbox': 'sync_slam_toolbox_node',
        'standard_robot_pp_ros2': 'standard_robot_pp_ros2_node',
        'nav2_controller': 'controller_server', 'nav2_planner': 'planner_server',
        'nav2_smoother': 'smoother_server', 'nav2_behaviors': 'behavior_server',
        'nav2_bt_navigator': 'bt_navigator', 'nav2_waypoint_follower': 'waypoint_follower',
        'nav2_velocity_smoother': 'velocity_smoother', 'nav2_lifecycle_manager': 'lifecycle_manager',
        'nav2_map_server': 'map_saver_server', 'tf2_ros': 'static_transform_publisher',
        'terrain_analysis': 'terrainAnalysis', 'terrain_analysis_ext': 'terrainAnalysisExt',
    }
    for package, exe in executables.items():
        path = Path(get_package_prefix(package))/'lib'/package/exe
        require(path.is_file() and os.access(path, os.X_OK), '缺少可执行文件 ' + str(path))
    imu = root/'install/pb2025_nav_bringup/lib/pb2025_nav_bringup/imu_frame_rotator'
    require(imu.is_file() and os.access(imu, os.X_OK) and
            imu.read_bytes() == (tools/'nav_sensor_spin.py').read_bytes(),
            'IMU 入口与源码不一致，请重新构建 pb2025_nav_bringup')
    plugin = root/'install/goal_approach_controller/lib/libgoal_approach_controller.so'
    require(plugin.is_file(), '缺失导航插件')
    share = root/'install/pb2025_nav_bringup/share/pb2025_nav_bringup'
    for item in ('launch/rm_navigation_reality_launch.py', 'launch/rviz_launch.py', 'launch/slam_launch.py',
                 'launch/navigation_launch.py', 'config/reality/nav2_params.yaml',
                 'config/reality/mppi_chassis.yaml', 'config/reality/mid360_user_config.json'):
        require((root/'src/pb2025_nav_bringup'/item).read_bytes() == (share/item).read_bytes(),
                '源码和安装文件不一致，请重新构建 ' + item)
    if args.mode == 'map':
        validate_map_files(args.map_yaml, args.prior_pcd)
        for package, exe in (('nav2_map_server', 'map_server'),
                             ('small_gicp_relocalization', 'small_gicp_relocalization_node')):
            path = Path(get_package_prefix(package))/'lib'/package/exe
            require(path.is_file() and os.access(path, os.X_OK), '缺少可执行文件 ' + str(path))
    mount = config(share, args.mode)
    if args.mode == 'map':
        print('先验地图模式（不开 SLAM）预检通过，未启动节点。雷达配置', mount)
        print('地图:', args.map_yaml)
        print('先验 PCD:', args.prior_pcd)
    else:
        print('离线预检通过，未启动节点。雷达配置', mount)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('slam', 'map'), default='slam')
    parser.add_argument('--map', dest='map_yaml', default='')
    parser.add_argument('--prior-pcd', dest='prior_pcd', default='')
    parser.add_argument('--dual-lidar', action=argparse.BooleanOptionalAction,
                        default=True, help='check T100 dual-lidar driver files')
    return parser.parse_args()


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        sys.exit(f'导航预检失败，{error}')
