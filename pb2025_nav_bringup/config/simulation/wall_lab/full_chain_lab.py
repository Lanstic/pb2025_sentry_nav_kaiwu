"""Production full-chain Gazebo regression for the chassis profile.

Sensor rays come from the real static bag through the real Gazebo Arena.
The ROS graph runs the production self-filter, pointcloud_to_laserscan,
sync_slam_toolbox, grid_margin, Nav2 costmaps/BT/GoalApproachController,
fake_vel_transform and chassis_drive relay. No hardware device is opened.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

# Keep this process and its simulated children in a private loopback domain.
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
os.environ.setdefault('ROS_DOMAIN_ID', '190')
os.environ.setdefault('IGN_IP', '127.0.0.1')
os.environ.setdefault('IGN_PARTITION', 'fullchain_lab')
for _k in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
           'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_NAMESPACE'):
    os.environ.pop(_k, None)

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, LaserScan, PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from scene import (DEFAULT_T100_CACHE, RADIUS, World, load_t100_cache,
                   patterns, rotate, wrap)
from native import Arena
from slam_map import PROJECT_Z_MAX, PROJECT_Z_MIN, transform_points

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
WARMUP_S = 2.0
TICK_S = .005
LOOP_S = .01
TICKS_PER_LOOP = 2
SCAN_PERIOD_S = .05


def point_at_distance(path, distance):
    path = np.asarray(path, float)
    remaining = max(0., distance)
    for a, b in zip(path[:-1], path[1:]):
        step = b - a
        seg = float(np.linalg.norm(step))
        if seg <= 1e-9:
            continue
        if remaining <= seg:
            return a + step * (remaining / seg)
        remaining -= seg
    return path[-1].copy()


def path_fraction(path, distance):
    return point_at_distance(path, distance)


def make_goal_dynamic(opt, goal):
    """Obstacle parked on the goal until --goal-block-s, then moved aside."""
    speed = max(0.05, float(getattr(opt, 'dynamic_speed', 0.6)))
    block_s = max(0.0, float(getattr(opt, 'goal_block_s', 10.0)))
    gx, gy = float(goal[0]), float(goal[1])
    leave_s = 3.0
    waypoints = [
        (0.0, gx, gy),
        (block_s, gx, gy),
        (block_s + leave_s / speed, gx, gy + leave_s),
    ]
    size = (0.6, 0.6, 0.9)
    return {'waypoints': waypoints, 'size': size}


def make_dynamic(opt):
    scenario = getattr(opt, 'dynamic_scenario', 'none')
    if scenario == 'none':
        return None
    speed = max(0.05, float(opt.dynamic_speed))
    start = max(0.0, float(opt.dynamic_start))
    size = (0.6, 0.6, 0.9)
    if scenario == 'crossing':
        # Cross the westbound path at x=-2.0 three seconds after start and
        # keep moving off the path instead of parking on it.
        half = 3.0 * speed
        waypoints = [(0.0, -2.0, -half), (start, -2.0, -half),
                     (start + (half + 6.0) / speed, -2.0, 6.0)]
    elif scenario == 'headon':
        # Approach the westbound robot from ahead (x=-4.0 toward the origin).
        waypoints = [(0.0, -4.0, 0.0), (start, -4.0, 0.0),
                     (start + 4.0 / speed, 0.0, 0.0)]
    elif scenario == 'trap':
        # Static obstacle close to the start so the robot begins inside its
        # costmap inflation zone (used to test inflation-zone escape).
        trap_x = float(getattr(opt, 'trap_x', -0.78))
        waypoints = [(0.0, trap_x, 0.0), (1000.0, trap_x, 0.0)]
    else:
        # Same-direction obstacle ahead, then abruptly stops after 1.5 s.
        move_end = start + 1.5
        x_end = -2.2 - 1.5 * speed
        waypoints = [(0.0, -2.2, 0.0), (start, -2.2, 0.0),
                     (move_end, x_end, 0.0), (move_end + 1000.0, x_end, 0.0)]
    return {'waypoints': waypoints, 'size': size}


def summarize_dynamic(rows, min_clearance_limit=0.10):
    values = []
    for row in rows:
        value = row.get('dynamic_clearance_m')
        if value is None or value == '':
            continue
        try:
            value = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            values.append(value)
    if not values:
        return dict(min_dynamic_clearance_m=None, dynamic_pass=True)
    minimum = float(min(values))
    return dict(min_dynamic_clearance_m=minimum,
                dynamic_pass=bool(minimum >= float(min_clearance_limit)))


def replace_value(obj):
    if isinstance(obj, dict):
        return {k: replace_value(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [replace_value(v) for v in obj]
    if isinstance(obj, str):
        return obj.replace('<robot_namespace>', '')
    return obj


def build_params(out, min_height, project_z_min=None, min_travel=0.1, min_heading=0.1,
                 scan_angle_increment=None, nav_profile='current', linear_limit=0.30,
                 smoother_accel=4.5, terrain_layer=False, use_speed_limiter=False,
                 localization_map=None, fake_base_mode='chassis', backup_plugin='stock',
                 progress_time=None, progress_radius=None, traversal_cost=None,
                 proactive_escape_cost=None):
    bringup = ROOT / 'pb2025_nav_bringup'
    directory = bringup / 'config/reality'
    params = yaml.safe_load((directory / 'nav2_params.yaml').read_text().replace(
        '$(find-pkg-share pb2025_nav_bringup)', str(bringup)))
    for name, override in yaml.safe_load((directory / 'mppi_chassis.yaml').read_text()).items():
        params[name]['ros__parameters'].update(override['ros__parameters'])
    params = replace_value(params)
    for name in ('global_costmap', 'local_costmap'):
        cm = params[name][name]['ros__parameters']
        if terrain_layer:
            # Keep the b9a4718 IntensityVoxelLayer + terrain_map/terrain_map_ext
            # observation sources; only make sure the stock static layer runs.
            plugins = list(cm.get('plugins', []))
            if 'intensity_voxel_layer' not in plugins:
                plugins.insert(1, 'intensity_voxel_layer')
            cm['plugins'] = plugins
        else:
            cm['plugins'] = ['static_layer', 'inflation_layer']
            cm.pop('intensity_voxel_layer', None)
        cm['static_layer']['plugin'] = 'nav2_costmap_2d::StaticLayer'
        cm['static_layer']['map_subscribe_transient_local'] = True
        if localization_map:
            cm['static_layer']['map_topic'] = '/map'
        else:
            cm['static_layer']['map_topic'] = (
                '/global_grid_input' if name == 'global_costmap' else '/map')
    if traversal_cost is not None:
        params['planner_server']['ros__parameters']['GridBased']['w_traversal_cost'] = float(
            traversal_cost)
    if proactive_escape_cost is not None:
        params['controller_server']['ros__parameters']['FollowPath']['proactive_escape_cost'] = float(
            proactive_escape_cost)
    if progress_time is not None:
        params['controller_server']['ros__parameters'].setdefault(
            'progress_checker', {})['movement_time_allowance'] = float(progress_time)
    if progress_radius is not None:
        params['controller_server']['ros__parameters'].setdefault(
            'progress_checker', {})['required_movement_radius'] = float(progress_radius)
    params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    # Use the production free-space recovery plugin when requested; otherwise
    # fall back to stock BackUp for configurations without pb_nav2_plugins.
    params['behavior_server']['ros__parameters']['backup']['plugin'] = (
        'pb_nav2_behaviors/BackUpFreeSpace' if backup_plugin == 'free_space'
        else 'nav2_behaviors/BackUp')
    if not localization_map:
        params['global_costmap']['global_costmap']['ros__parameters'].update(
            width=5, height=5, origin_x=-2.5, origin_y=-2.5)
    if localization_map:
        params.setdefault('map_server', {}).setdefault('ros__parameters', {})[
            'yaml_filename'] = str(localization_map)
    params['pointcloud_to_laserscan']['ros__parameters'].update(
        target_frame='base_footprint', min_height=min_height, max_height=1.5,
        min_intensity=0.0, max_intensity=255.0)
    if scan_angle_increment is not None:
        params['pointcloud_to_laserscan']['ros__parameters']['angle_increment'] = float(
            scan_angle_increment)
    params['slam_toolbox']['ros__parameters'].update(
        scan_topic='obstacle_scan', base_frame='base_footprint',
        odom_frame='odom', map_frame='map', mode='mapping',
        minimum_travel_distance=min_travel, minimum_travel_heading=min_heading)
    env_inflation = os.environ.get('WALL_INFLATION_RADIUS', '')
    if env_inflation:
        radius = float(env_inflation)
        for name in ('global_costmap', 'local_costmap'):
            params[name][name]['ros__parameters']['inflation_layer']['inflation_radius'] = radius
    if nav_profile in ('b9', 'release'):
        # b9/release profile: smoother in the final velocity chain, 600x30
        # MPPI budget and the nav base frame gimbal_yaw_fake. The release
        # profile keeps the release inflation radius/cost scale (0.40/3.0).
        fp = params['controller_server']['ros__parameters']['FollowPath']
        fp.update(
            time_steps=30, batch_size=600,
            vx_max=float(linear_limit), vx_min=-float(linear_limit),
            vy_max=float(linear_limit), vy_min=-float(linear_limit),
            vx_std=0.4, vy_std=0.4, wz_max=0.0)
        params['controller_server']['ros__parameters'].setdefault(
            'general_goal_checker', {}).update(
            plugin='nav2_controller::SimpleGoalChecker', stateful=True,
            xy_goal_tolerance=0.15, yaw_goal_tolerance=6.28)
        vs = params['velocity_smoother']['ros__parameters']
        vs.update(
            max_velocity=[float(linear_limit), float(linear_limit), 0.0],
            min_velocity=[-float(linear_limit), -float(linear_limit), 0.0],
            max_accel=[float(smoother_accel), float(smoother_accel), 5.0],
            max_decel=[-float(smoother_accel), -float(smoother_accel), -5.0])
        for node_name in ('bt_navigator', 'behavior_server'):
            params[node_name]['ros__parameters']['robot_base_frame'] = 'gimbal_yaw_fake'
        for name in ('global_costmap', 'local_costmap'):
            cm = params[name][name]['ros__parameters']
            cm['robot_base_frame'] = 'gimbal_yaw_fake'
            if nav_profile == 'b9':
                cm['inflation_layer'].update(cost_scaling_factor=4.0,
                                             inflation_radius=0.70)
            else:
                cm['inflation_layer'].update(cost_scaling_factor=3.0,
                                             inflation_radius=0.35)
        if env_inflation:
            radius = float(env_inflation)
            for name in ('global_costmap', 'local_costmap'):
                params[name][name]['ros__parameters']['inflation_layer']['inflation_radius'] = radius
        params['fake_vel_transform']['ros__parameters'].update(
            input_cmd_vel_topic='cmd_vel_nav2_result',
            output_cmd_vel_topic='/cmd_vel_raw',
            spin_while_moving=True, init_spin_speed=0.0, always_spin=False,
            chassis_frame='base_footprint',
            chassis_joint_topic='serial/gimbal_joint_state',
            chassis_yaw_joint='gimbal_yaw_odom_joint',
            chassis_motion_topic='serial/robot_motion',
            base_frame_mode=fake_base_mode)
    else:
        params['fake_vel_transform']['ros__parameters'].update(
            spin_while_moving=True, init_spin_speed=0.0, always_spin=False)
    if use_speed_limiter:
        params['fake_vel_transform']['ros__parameters']['input_cmd_vel_topic'] = (
            'cmd_vel_speed_limited')
    params.setdefault('controller_server', {}).setdefault('ros__parameters', {})
    if project_z_min is not None:
        params['pointcloud_to_laserscan']['ros__parameters']['min_height'] = project_z_min
    follow_params = params['controller_server']['ros__parameters']['FollowPath']
    for env_name, key in (
            ('WALL_APPROACH_DISTANCE', 'approach_distance'),
            ('WALL_APPROACH_VELOCITY', 'approach_velocity'),
            ('WALL_APPROACH_TRANSITION', 'approach_transition_distance')):
        if env_name in os.environ:
            follow_params[key] = float(os.environ[env_name])
    if os.environ.get('WALL_SMOOTHER', '') == 'minimum_snap':
        ss = params.setdefault('smoother_server', {}).setdefault('ros__parameters', {})
        ss['smoother_plugins'] = ['minimum_snap_smoother']
        ss['costmap_topic'] = 'global_costmap/costmap_raw'
        ss['footprint_topic'] = 'global_costmap/published_footprint'
        ss['minimum_snap_smoother'] = {
            'plugin': 'pb_minimum_snap_smoother::MinimumSnapSmoother',
            'obstacle_cost_threshold': float(os.environ.get('SNAP_COST_THRESHOLD', '200')),
            'simplify_tolerance': float(os.environ.get('SNAP_TOL', '0.05')),
            'control_spacing': float(os.environ.get('SNAP_SPACING', '0.6')),
            'max_control_points': int(os.environ.get('SNAP_MAX_POINTS', '30')),
            'max_speed': float(os.environ.get('SNAP_MAX_SPEED', '1.2')),
            'max_acc': float(os.environ.get('SNAP_MAX_ACC', '4.5')),
            'corridor_range': float(os.environ.get('SNAP_CORRIDOR', '2.5')),
            'collision_iterations': int(os.environ.get('SNAP_ITERS', '4')),
            'time_limit': float(os.environ.get('SNAP_TL', '1.0')),
            'norm_time': os.environ.get('SNAP_NORM_TIME', '0') == '1',
            'constrain_init_velocity': os.environ.get('SNAP_INIT_VEL', '0') == '1',
        }
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
            ROOT / 'pb2025_nav_bringup/behavior_trees/'
            'navigate_to_pose_w_replanning_and_smoothing.xml')
    path = out / 'params.yaml'
    path.write_text(yaml.safe_dump(params, sort_keys=False))
    return path


def _prefix_exe(package, executable):
    return str(Path(get_package_prefix(package)) / 'lib' / package / executable)


class FullChain(Node):
    def __init__(self, opt, world, path, params_file):
        super().__init__('full_chain_lab')
        self.opt = opt
        self.world = world
        self.path = path
        raw_distances = getattr(opt, 'waypoint_distances', '')
        distances = ([float(v) for v in raw_distances.split(',') if v.strip()]
                     if raw_distances else [opt.goal_distance])
        if not distances or any(not math.isfinite(d) or d < 0. for d in distances):
            raise ValueError('waypoint distances must be finite and non-negative')
        raw_goal_xy = getattr(opt, 'goal_xy', '') or ''
        if raw_goal_xy.strip():
            parts = [v.strip() for v in raw_goal_xy.split(',')]
            if len(parts) != 2:
                raise ValueError('goal_xy must be "x,y"')
            self.waypoints = [np.array([float(parts[0]), float(parts[1])])]
        else:
            self.waypoints = [point_at_distance(path, d) for d in distances]
        self.goal = self.waypoints[-1]
        self.active_goal = self.waypoints[0]
        self.goal_idx = 0
        self.waypoint_results = []
        self.leg_started_sim_time = None
        self.first_goal_sent_at = None
        self.rng = np.random.default_rng(opt.seed)
        self.dual_lidar = bool(getattr(opt, 'dual_lidar', False))
        self.t100 = None
        self.t100_index = 0
        self.t100_points = []
        if self.dual_lidar:
            cache_dir = getattr(opt, 't100_cache_dir', None) or DEFAULT_T100_CACHE
            self.t100 = load_t100_cache(cache_dir, getattr(opt, 't100_mode', 'full'))
        raw_patterns = list(patterns(opt.bag, limit=470, offset=10))
        # Adjacent bag messages cover complementary half-FOVs. Merge each
        # pair into one full-FOV scan using only the real recorded rays.
        self.pattern_pairs = [(raw_patterns[i], raw_patterns[i+1])
                              for i in range(0, len(raw_patterns)-1, 2)]
        self.pattern_order = np.random.default_rng(opt.seed + 123).permutation(len(self.pattern_pairs))
        self.pattern_index = 0
        self.state = np.zeros(8)
        self.state_hist = [self.state.copy()]
        self.odom_delay_s = max(0., float(getattr(opt, 'odom_delay_ms', 0.)) / 1000.)
        self.world = world
        # T100 cache is loaded above; world geometry is shared by both sensors.
        self.dynamic_collisions = 0
        self.min_dynamic_clearance = float('inf')
        self.arena = Arena(str(world_file_for(opt.out_scene)))
        self.cmd = Twist()
        self.cmd_t = None
        self.cmd_raw = Twist()
        self.cmd_raw_t = None
        self.cmd_ctrl = Twist()
        self.cmd_ctrl_t = None
        self.cmd_lim = Twist()
        self.cmd_lim_t = None
        self.cmd_gimbal = None
        self.cmd_gimbal_t = None
        self.odom_fake = None
        self.odom_fake_t = None
        self.map_msg = None
        self.map_t = None
        self.grid_msg = None
        self.grid_t = None
        self.plan = None
        self.plan_t = None
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.pub_scan = self.create_publisher(PointCloud2, '/registered_scan', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odometry', 10)
        self.pub_lidar_odom = self.create_publisher(Odometry, '/lidar_odometry', 10)
        self.pub_joint = self.create_publisher(JointState, '/serial/gimbal_joint_state', 50)
        self.pub_motion = self.create_publisher(Twist, '/serial/robot_motion', 10)
        self.pub_cmd_gimbal = self.create_publisher(JointState, '/cmd_gimbal_joint', 10)
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, '/cmd_vel', lambda m: self.set_twist('cmd', m), 10)
        self.create_subscription(Twist, '/cmd_vel_raw', lambda m: self.set_twist('raw', m), 10)
        self.create_subscription(Twist, '/cmd_vel_controller', lambda m: self.set_twist('ctrl', m), 10)
        self.create_subscription(Twist, '/cmd_vel_speed_limited',
                                 lambda m: self.set_twist('lim', m), 10)
        self.create_subscription(JointState, '/cmd_gimbal_joint', self.on_gimbal, 10)
        self.create_subscription(Odometry, '/odometry_fake', self.on_odom_fake, best)
        self.create_subscription(NavPath, '/plan', self.on_plan, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(PointCloud2, '/cloud_no_self', self.on_debug_cloud, best)
        self.create_subscription(LaserScan, '/obstacle_scan', self.on_debug_scan, best)
        self.create_subscription(OccupancyGrid, '/global_grid_input', self.on_grid,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_future = None
        self.goal_handle = None
        self.result_future = None
        self.goal_grid_ready = True
        self.goal_sent_at = None
        self.goal_sent_sim_time = None
        self.goal_sent_nominal_wall = None
        self.result_at = None
        self.result_trial_t = None
        self.status = None
        self.loop_start_wall = None
        self.first_odom_after_goal = None
        self.first_odom_wall = None
        self.done_reason = None
        self.trace = []
        self.map_margins = []
        self.map_warning_frames = 0
        self.last_odom_pub = None
        self.last_tf_pub = None
        self.last_scan_pub = None
        self.odom_stamps = []
        self.odom_ages = []
        self.tf_ages = []
        self.scan_ages = []
        self.last_map_update = None
        self.debug_counts = dict(cloud=0, scan=0, map=0, global_grid=0)
        self.warmup_scan_frames = 0
        self.warmup_low_endpoints = [[] for _ in world.low_boxes]
        self.cloud_width_sum = 0
        self.cloud_width_max = 0
        self.last_odom_stamp_msg = None
        self.max_gap_ms = 0.
        self.sim_time = 0.
        self.loop_count = 0
        self.trial_t = 0.
        self.last_tick_wall = time.monotonic()
        self.odom_fault_active = False
        self.gimbal_target = None
        self.initial_yaw = 0.
        self.start_wall = time.monotonic()
        # start static transforms (map->odom identity and gimbal_yaw->front_mid360)
        self.send_static_stage = True

    def set_twist(self, name, msg):
        stamp = self.get_clock().now()
        if name == 'cmd':
            self.cmd, self.cmd_t = msg, stamp
        elif name == 'raw':
            self.cmd_raw, self.cmd_raw_t = msg, stamp
        elif name == 'lim':
            self.cmd_lim, self.cmd_lim_t = msg, stamp
        else:
            self.cmd_ctrl, self.cmd_ctrl_t = msg, stamp

    def on_debug_cloud(self, msg):
        self.debug_counts['cloud'] += 1
        self.debug_cloud_w = getattr(self, 'debug_cloud_w', msg.width)
        self.debug_cloud_w = msg.width
        self.cloud_width_sum += int(msg.width)
        self.cloud_width_max = max(self.cloud_width_max, int(msg.width))

    def on_debug_scan(self, msg):
        self.debug_counts['scan'] += 1
        import numpy as _np
        r = _np.asarray(msg.ranges, dtype=float)
        finite = r[_np.isfinite(r)]
        idx = _np.flatnonzero(_np.isfinite(r))
        ang = msg.angle_min + idx * msg.angle_increment if len(idx) else _np.array([])
        ep = _np.c_[r[idx]*_np.cos(ang), r[idx]*_np.sin(ang)] if len(idx) else _np.zeros((0, 2))
        if self.goal_sent_sim_time is None:
            # Before the goal the chassis stays at the origin/yaw 0, so scan
            # endpoints are directly comparable with world low-box coordinates.
            self.warmup_scan_frames += 1
            for i, (x0, y0, x1, y1, _h) in enumerate(self.world.low_boxes):
                inside = ((ep[:, 0] >= x0 - .05) & (ep[:, 0] <= x1 + .05) &
                          (ep[:, 1] >= y0 - .05) & (ep[:, 1] <= y1 + .05))
                self.warmup_low_endpoints[i].append(int(inside.sum()))
        cells = set((int(_np.floor((x+10)/.05)), int(_np.floor((y+10)/.05))) for x, y in ep)
        self.debug_scan = dict(n=len(r), finite=len(finite),
                               rmin=float(finite.min()) if len(finite) else None,
                               rmax=float(finite.max()) if len(finite) else None,
                               amin=float(ang.min()) if len(ang) else None,
                               amax=float(ang.max()) if len(ang) else None,
                               full360=bool(len(idx) and (ang.min() < -2.5) and (ang.max() > 2.5)),
                               ep_bounds=[float(ep[:,0].min()), float(ep[:,1].min()), float(ep[:,0].max()), float(ep[:,1].max())] if len(ep) else None,
                               ep_cells=len(cells),
                               frame=msg.header.frame_id,
                               stamp=(msg.header.stamp.sec, msg.header.stamp.nanosec))

    def on_gimbal(self, msg):
        names = list(msg.name)
        if 'gimbal_yaw_joint' in names:
            idx = names.index('gimbal_yaw_joint')
            if idx < len(msg.position) and math.isfinite(msg.position[idx]):
                self.cmd_gimbal = float(msg.position[idx])
                self.cmd_gimbal_t = time.monotonic()

    def on_odom_fake(self, msg):
        self.odom_fake = msg
        self.odom_fake_t = time.monotonic()

    def on_plan(self, msg):
        if msg.poses:
            self.plan = msg
            self.plan_t = time.monotonic()

    def on_grid(self, msg):
        self.debug_counts['global_grid'] += 1
        i = msg.info
        if msg.header.frame_id == 'map' and i.resolution > 0 and i.width*i.height == len(msg.data) > 0:
            self.grid_msg = msg
            self.grid_t = time.monotonic()

    def on_map(self, msg):
        i = msg.info
        if msg.header.frame_id == 'map' and i.resolution > 0 and i.width*i.height == len(msg.data) > 0:
            self.map_msg = msg
            self.map_t = time.monotonic()
            self.debug_counts['map'] += 1

    def publish_static(self):
        # Static map->odom and gimbal_yaw->front_mid360 are launched as
        # production tf2_ros static_transform_publisher processes.
        return

    def in_fault_window(self, phase):
        if self.goal_sent_sim_time is None:
            return False
        if phase == 'stall' and self.opt.stall_ms > 0:
            return self.opt.stall_at <= self.trial_t < self.opt.stall_at + self.opt.stall_ms/1000.
        if phase == 'startup' and self.opt.startup_stale_ms > 0:
            return self.trial_t < self.opt.startup_stale_ms/1000.
        return False

    def odom_fresh(self):
        if self.cmd_t is None:
            return Twist()
        age = (self.get_clock().now() - self.cmd_t).nanoseconds*1e-9
        if not 0 <= age <= .3:
            return Twist()
        return self.cmd

    def gimbal_rate(self, state):
        base = float(state[3])
        wz = float(state[6])
        joint = float(state[7])
        lidar = base + joint
        # auto-aim reverse search: after waypoint/goal is sent, gimbal world
        # yaw sweeps at -search_rate (opposite positive chassis spin). Before
        # the goal it holds its current world yaw like the production stack.
        search_rate = float(getattr(self.opt, 'gimbal_search_rate', 0.0) or 0.0)
        if search_rate > 0.0 and self.goal_sent_sim_time is not None:
            rate = -abs(search_rate) - wz
            return float(np.clip(rate, -self.opt.gimbal_max_rate, self.opt.gimbal_max_rate))
        if self.cmd_gimbal is None or time.monotonic()-self.cmd_gimbal_t > .3:
            target = lidar
        else:
            target = self.cmd_gimbal
        err = wrap(target - lidar)
        rate = -wz + float(np.clip(self.opt.gimbal_gain * err, -1.2, 1.2))
        return float(np.clip(rate, -self.opt.gimbal_max_rate, self.opt.gimbal_max_rate))

    def dynamic_time(self):
        if self.goal_sent_sim_time is None:
            return 0.0
        return max(0.0, self.sim_time - self.goal_sent_sim_time)

    def step(self, n=TICKS_PER_LOOP):
        for _ in range(n):
            cmd = self.odom_fresh()
            speed_ok = math.isfinite(cmd.linear.x) and math.isfinite(cmd.linear.y)
            vx, vy = (float(cmd.linear.x), float(cmd.linear.y)) if speed_ok else (0., 0.)
            wz_cmd = float(cmd.angular.z) if math.isfinite(cmd.angular.z) else 0.
            # Model the measured wheel translation gain (relay 0.70 x firmware sqrt2).
            vx *= self.opt.plant_translation_gain * self.opt.wheel_scale
            vy *= self.opt.plant_translation_gain * self.opt.wheel_scale
            speed = math.hypot(vx, vy)
            if self.opt.wheel_yaw_drift_per_m:
                wz_cmd += self.opt.wheel_yaw_drift_per_m * speed
            rate = self.gimbal_rate(self.state)
            dyn_pose = self.world.dynamic_pose(self.dynamic_time())
            if dyn_pose is None:
                dyn_u = [0.0, 0.0, 0.0, 0.0]
            else:
                dyn_u = [1.0, dyn_pose[0], dyn_pose[1], dyn_pose[2] / 2.0]
            self.state = self.arena.step([vx, vy, wz_cmd, rate, *dyn_u], 1)[0]
            self.sim_time = float(self.state[0])
            if self.goal_sent_sim_time is None:
                self.trial_t = 0.
            else:
                self.trial_t = max(0., self.sim_time - self.goal_sent_sim_time)
            if self.world.dynamic is not None:
                dclear = (self.world.dynamic_distance(
                    self.state[1], self.state[2], self.dynamic_time()) - RADIUS)
                self.min_dynamic_clearance = min(self.min_dynamic_clearance, dclear)
                if dclear < -0.02:
                    self.dynamic_collisions += 1
            self.state_hist.append(self.state.copy())
            if len(self.state_hist) > 40:
                self.state_hist = self.state_hist[-40:]
            self.loop_count += 1

    def publish_scan(self):
        if self.in_fault_window('stall') and self.opt.stall_scan:
            return
        states = np.asarray(self.state_hist[-11:])
        if len(states) < 11:
            return
        pair = self.pattern_pairs[self.pattern_order[self.pattern_index % len(self.pattern_order)]]
        self.pattern_index += 1
        parts = []
        for pattern in pair:
            scan, _ = self.world.scan(
                states, pattern, self.rng, False, self.opt.scan_noise_scale,
                sim_time=self.dynamic_time())
            parts.append(scan[1])
        mid_pts = np.vstack(parts)[::self.opt.scan_stride]
        if self.dual_lidar and self.t100 is not None:
            frame = self.t100_index % self.t100['frames']
            self.t100_index += 1
            start, end = self.t100['offset'][frame:frame+2]
            dirs = self.t100['dirs'][start:end]
            block = self.t100['block'][start:end]
            stride = max(1, int(getattr(self.opt, 't100_stride', 1) or 1))
            if stride > 1:
                dirs = dirs[::stride]
                block = block[::stride]
            t100_scan, _ = self.world.scan_t100(
                states, dirs, block, self.rng, False, self.opt.scan_noise_scale,
                sim_time=self.dynamic_time())
            self.t100_points.append(int(len(t100_scan[1])))
            if len(self.t100_points) > 2000:
                self.t100_points = self.t100_points[-2000:]
            pts = np.vstack([mid_pts, t100_scan[1]])
        else:
            pts = mid_pts
        if self.opt.publish_raw:
            cloud_pts = pts
        else:
            cloud_pts = self.filter_cloud(pts)
        pose = (float(self.state[1]), float(self.state[2]),
                float(self.state[3]) + float(self.state[7]))
        world_pts = transform_points(cloud_pts, pose)
        msg = PointCloud2()
        msg.header.frame_id = 'odom'
        msg.header.stamp = (self.last_odom_stamp_msg if self.last_odom_stamp_msg is not None
                            else self.get_clock().now().to_msg())
        msg.height = 1
        msg.width = len(world_pts)
        msg.fields = [PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(world_pts)
        msg.is_dense = True
        msg.data = world_pts.astype('<f4').tobytes()
        self.pub_scan.publish(msg)
        self.last_scan_pub = time.monotonic()

    def filter_cloud(self, pts):
        # The production self_filter node consumes /registered_scan. For the
        # raw/cylinder/ground/full matrix the filter node is configured per run;
        # publishing registered_scan here lets that real node do the filtering.
        return pts

    def publish_odom_tf(self):
        if self.in_fault_window('stall') or self.in_fault_window('startup'):
            return
        now = self.get_clock().now()
        if self.first_odom_wall is None:
            self.first_odom_wall = time.monotonic()
        if self.goal_sent_sim_time is not None and self.first_odom_after_goal is None:
            self.first_odom_after_goal = time.monotonic()
        stamp = now.to_msg()
        s = self.state
        if self.odom_delay_s > 0.0:
            if len(self.state_hist) > 1:
                target_t = self.sim_time - self.odom_delay_s
                candidate = min(self.state_hist,
                                key=lambda row: abs(float(row[0]) - target_t))
                if float(candidate[0]) <= self.sim_time:
                    s = candidate
            delay_ns = int(round(self.odom_delay_s * 1e9))
            sec = stamp.sec
            nsec = stamp.nanosec - delay_ns
            while nsec < 0:
                nsec += 1000000000
                sec -= 1
            stamp.sec = sec
            stamp.nanosec = nsec
        base_yaw = float(s[3])
        lidar_yaw = base_yaw + float(s[7])
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = 'odom'
        od.child_frame_id = 'gimbal_yaw'
        od.pose.pose.position.x = float(s[1])
        od.pose.pose.position.y = float(s[2])
        od.pose.pose.position.z = 0.0
        od.pose.pose.orientation.z = math.sin(lidar_yaw/2)
        od.pose.pose.orientation.w = math.cos(lidar_yaw/2)
        vx, vy = rotate(float(s[4]), float(s[5]), -base_yaw)
        od.twist.twist.linear.x = vx
        od.twist.twist.linear.y = vy
        od.twist.twist.angular.z = float(s[6])
        self.pub_odom.publish(od)
        # terrain_analysis subscribes lidar_odometry; the archived simulation
        # uses the same odometry pose for the vehicle origin.
        od_lidar = Odometry()
        od_lidar.header = od.header
        od_lidar.child_frame_id = 'front_mid360'
        od_lidar.pose = od.pose
        od_lidar.twist = od.twist
        self.pub_lidar_odom.publish(od_lidar)
        self.odom_stamps.append((time.monotonic(), stamp.sec + stamp.nanosec*1e-9))
        self.odom_ages.append(0.)
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = float(s[1])
        tf.transform.translation.y = float(s[2])
        tf.transform.rotation.z = math.sin(base_yaw/2)
        tf.transform.rotation.w = math.cos(base_yaw/2)
        self.tf_broadcaster.sendTransform(tf)
        self.last_odom_stamp_msg = stamp
        self.last_odom_pub = time.monotonic()
        self.last_tf_pub = self.last_odom_pub

    def publish_joint_motion(self):
        now = self.get_clock().now()
        s = self.state
        base_yaw, joint = float(s[3]), float(s[7])
        j = JointState()
        j.header.stamp = now.to_msg()
        j.name = ['gimbal_yaw_odom_joint', 'gimbal_yaw_joint', 'gimbal_pitch_joint']
        j.position = [joint, base_yaw + joint, 0.0]
        self.pub_joint.publish(j)
        m = Twist()
        vx, vy = rotate(float(s[4]), float(s[5]), -base_yaw)
        m.linear.x = vx * self.opt.wheel_feedback_scale
        m.linear.y = vy * self.opt.wheel_feedback_scale
        m.angular.z = float(s[6]) * self.opt.wheel_feedback_yaw_scale
        self.pub_motion.publish(m)

    def sample_state(self, t):
        s = self.state
        cmd = self.odom_fresh()
        now = time.monotonic()
        cmd_speed = math.hypot(cmd.linear.x, cmd.linear.y)
        actual_speed = math.hypot(float(s[4]), float(s[5]))
        if self.odom_stamps:
            odom_age = max(0., (self.get_clock().now().nanoseconds*1e-9 - self.odom_stamps[-1][1])*1000)
        else:
            odom_age = 999999.
        self.odom_ages.append(odom_age)
        self.tf_ages.append(odom_age)
        scan_age = (now - self.last_scan_pub)*1000 if self.last_scan_pub else 999999.
        self.scan_ages.append(scan_age)
        margin = None
        if self.map_msg is not None:
            info = self.map_msg.info
            q = info.origin.orientation
            # map orientation is identity in this loop
            x0, y0 = info.origin.position.x, info.origin.position.y
            x1 = x0 + info.width * info.resolution
            y1 = y0 + info.height * info.resolution
            margin = min(s[1]-x0, x1-s[1], s[2]-y0, y1-s[2]) - RADIUS
            self.map_margins.append(margin)
            if margin < 0:
                self.map_warning_frames += 1
        clearance = float(self.world.distance(s[1], s[2]) - RADIUS)
        if self.world.dynamic is None:
            dyn_clearance = None
        else:
            dyn_clearance = float(
                self.world.dynamic_distance(s[1], s[2], self.dynamic_time()) - RADIUS)
        axis = wrap(float(s[3]) + float(s[7]) + math.pi/2)
        plan_tan = None
        if self.plan is not None and len(self.plan.poses) >= 2:
            pts = np.array([[pp.pose.position.x, pp.pose.position.y] for pp in self.plan.poses])
            i = int(np.argmin(np.linalg.norm(pts - np.array([s[1], s[2]]), axis=1)))
            a = pts[max(0, i-10)]
            b = pts[min(len(pts)-1, i+10)]
            if np.linalg.norm(b-a) > 1e-9:
                plan_tan = math.degrees(math.atan2(b[1]-a[1], b[0]-a[0]))
        self.trace.append(dict(
            t=round(t, 4), sim_til=round(self.sim_time, 4),
            x=float(s[1]), y=float(s[2]), yaw=float(s[3]), q=float(s[7]),
            lidar_yaw=float(s[3])+float(s[7]),
            vx_actual=float(s[4]), vy_actual=float(s[5]), wz_actual=float(s[6]),
            speed_actual=actual_speed, cmd_speed=cmd_speed,
            cmd_vx=float(cmd.linear.x), cmd_vy=float(cmd.linear.y),
            cmd_wz=float(cmd.angular.z),
            cmd_raw_speed=math.hypot(self.cmd_raw.linear.x, self.cmd_raw.linear.y),
            cmd_ctrl_speed=math.hypot(self.cmd_ctrl.linear.x, self.cmd_ctrl.linear.y),
            cmd_lim_speed=math.hypot(self.cmd_lim.linear.x, self.cmd_lim.linear.y),
            gimbal_axis_deg=math.degrees(axis),
            plan_tangent_deg=plan_tan, clearance=clearance,
            dynamic_clearance_m=dyn_clearance,
            odom_age_ms=odom_age, scan_age_ms=scan_age,
            map_margin=margin, pattern=self.pattern_index))

    def duration_exceeded(self):
        return self.trial_t > self.opt.max_trial_s

    def send_goal(self):
        now = time.monotonic()
        self.goal_sent_at = now
        if self.goal_sent_sim_time is None:
            self.goal_sent_sim_time = self.sim_time
            self.first_goal_sent_at = now
        self.goal_sent_nominal_wall = now
        self.leg_started_sim_time = self.sim_time
        self.goal_future = None
        self.goal_handle = None
        self.result_future = None
        self.status = None
        self.result_at = None
        self.result_trial_t = None
        self.done_reason = None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(self.active_goal[0])
        goal.pose.pose.position.y = float(self.active_goal[1])
        goal.pose.pose.orientation.w = 1.
        self.goal_future = self.action.send_goal_async(goal)
        self.goal_sent_shape = (self.active_goal[0], self.active_goal[1])

    def process_action(self):
        if self.goal_future is not None and self.goal_future.done() and self.goal_handle is None:
            self.goal_handle = self.goal_future.result()
            if self.goal_handle is not None and self.goal_handle.accepted:
                self.result_future = self.goal_handle.get_result_async()
            else:
                self.done_reason = 'rejected'
        if self.result_future is not None and self.result_future.done() and self.status is None:
            result = self.result_future.result()
            status = result.status
            err = float(math.hypot(self.state[1] - self.active_goal[0],
                                   self.state[2] - self.active_goal[1]))
            self.waypoint_results.append(dict(
                index=self.goal_idx, status=int(status), error_m=err,
                t=self.trial_t,
                leg_s=(None if self.leg_started_sim_time is None
                       else self.sim_time - self.leg_started_sim_time)))
            if (status == GoalStatus.STATUS_SUCCEEDED
                    and self.goal_idx + 1 < len(self.waypoints)):
                self.goal_idx += 1
                self.active_goal = self.waypoints[self.goal_idx]
                self.send_goal()
                return False
            self.status = status
            self.result_at = time.monotonic()
            self.result_trial_t = self.trial_t
            self.done_reason = 'result'
        if self.goal_handle is not None and self.result_future is not None and not self.result_future.done():
            if time.monotonic() - self.goal_sent_at > self.opt.goal_timeout_s:
                self.done_reason = 'timeout'
                self.goal_handle.cancel_goal_async()
        if self.done_reason == 'result' and time.monotonic() - self.result_at > 2.0:
            return True
        if self.done_reason in ('timeout', 'rejected') and (
                self.done_reason == 'rejected' or time.monotonic() - self.goal_sent_at > self.opt.goal_timeout_s + 1.0):
            return True
        return False


def world_file_for(out_scene):
    return out_scene


def _debug_cells(m, goal, state):
    import numpy as _np
    info = m.info
    arr = _np.asarray(m.data, dtype=_np.int8).reshape(info.height, info.width)
    def rc(x, y):
        return (int(math.floor((x-info.origin.position.x)/info.resolution)),
                int(math.floor((y-info.origin.position.y)/info.resolution)))
    gx, gy = rc(goal[0], goal[1])
    rx, ry = rc(state[1], state[2])
    vals = {}
    for label, r, c in (('goal', gy, gx), ('robot', ry, rx)):
        vals[label] = None if not (0 <= r < info.height and 0 <= c < info.width) else int(arr[r, c])
    vals['goal_window'] = None if not (0 <= gy-2 < info.height and 0 <= gx-2 < info.width) else arr[max(0,gy-2):gy+3, max(0,gx-2):gx+3].tolist()
    vals['robot_window'] = None if not (0 <= ry-2 < info.height and 0 <= rx-2 < info.width) else arr[max(0,ry-2):ry+3, max(0,rx-2):rx+3].tolist()
    vals['flipped_goal'] = int(arr[info.height-1-gy, gx]) if (0 <= info.height-1-gy < info.height and 0 <= gx < info.width) else None
    vals['flipped_robot'] = int(arr[info.height-1-ry, rx]) if (0 <= info.height-1-ry < info.height and 0 <= rx < info.width) else None
    fy, fx = _np.where(arr == 100)
    fwy = info.origin.position.y + (info.height-1-fy+.5)*info.resolution
    fwx = info.origin.position.x + (fx+.5)*info.resolution
    vals['flip_occ_bounds'] = [float(fwx.min()), float(fwy.min()), float(fwx.max()), float(fwy.max())] if len(fx) else None
    fy, fx = _np.where(arr == 0)
    fwy = info.origin.position.y + (info.height-1-fy+.5)*info.resolution
    fwx = info.origin.position.x + (fx+.5)*info.resolution
    vals['flip_free_bounds'] = [float(fwx.min()), float(fwy.min()), float(fwx.max()), float(fwy.max())] if len(fx) else None
    vals['counts'] = {int(v): int((arr == v).sum()) for v in _np.unique(arr)}
    ys, xs = _np.where(arr == 0)
    if len(xs):
        wx = info.origin.position.x + (xs + .5) * info.resolution
        wy = info.origin.position.y + (ys + .5) * info.resolution
        vals['free_bounds'] = [float(wx.min()), float(wy.min()), float(wx.max()), float(wy.max())]
    ys, xs = _np.where(arr == 100)
    if len(xs):
        wx = info.origin.position.x + (xs + .5) * info.resolution
        wy = info.origin.position.y + (ys + .5) * info.resolution
        vals['occ_bounds'] = [float(wx.min()), float(wy.min()), float(wx.max()), float(wy.max())]
    return vals


def launch_nodes(opt, params_file, out):
    procs = []

    def spawn(name, argv):
        log = (out / f'{name}.log').open('w')
        procs.append((name, subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT,
                                             cwd=out, env=os.environ.copy())))

    def ros_exe(pkg, exe):
        return _prefix_exe(pkg, exe)

    spawn('self_filter', [
        sys.executable, str(ROOT / 'tools/pointcloud_self_filter.py'), '--ros-args',
        '-r', '__node:=pointcloud_self_filter',
        '-p', 'input_topic:=/registered_scan',
        '-p', 'output_topic:=/cloud_no_self',
        '-p', f'robot_radius:={opt.self_filter_radius}',
        '-p', f'filter_ground:={"true" if opt.self_filter_ground else "false"}',
        '-p', 'z_min:=0.0', '-p', 'z_max:=1.0', '-p', 'map_frame:=odom'])
    if getattr(opt, 'near_detector', False):
        spawn('near_detector', [
            sys.executable, str(ROOT / 'tools/near_obstacle_detector.py'), '--ros-args',
            '-r', '__node:=near_obstacle_detector',
            '-p', 'input_topic:=/cloud_no_self',
            '-p', 'output_topic:=/near_obstacle_cloud'])
    if getattr(opt, 'terrain_layer', False):
        spawn('terrain_analysis', [
            ros_exe('terrain_analysis', 'terrainAnalysis'),
            '--ros-args', '--params-file', str(params_file),
            '-r', '__node:=terrain_analysis'])
        spawn('terrain_analysis_ext', [
            ros_exe('terrain_analysis_ext', 'terrainAnalysisExt'),
            '--ros-args', '--params-file', str(params_file),
            '-r', '__node:=terrain_analysis_ext'])
    spawn('pointcloud_to_laserscan', [
        '/opt/ros/humble/lib/pointcloud_to_laserscan/pointcloud_to_laserscan_node',
        '--ros-args', '-r', '__node:=pointcloud_to_laserscan',
        '--params-file', str(params_file),
        '-r', 'cloud_in:=cloud_no_self', '-r', 'scan:=obstacle_scan'])
    localization = bool(getattr(opt, 'localization_map', None))
    if localization:
        spawn('map_server', [
            ros_exe('nav2_map_server', 'map_server'), '--ros-args',
            '--params-file', str(params_file)])
    else:
        spawn('slam_toolbox', [
            '/opt/ros/humble/lib/slam_toolbox/sync_slam_toolbox_node',
            '--ros-args', '-r', '__node:=slam_toolbox', '--params-file', str(params_file)])
        spawn('grid_margin', [
            sys.executable, str(ROOT / 'tools/navigation_diagnostics/grid_margin.py')])
    spawn('static_map_odom', [
        '/opt/ros/humble/lib/tf2_ros/static_transform_publisher',
        '--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
        '--frame-id', 'map', '--child-frame-id', 'odom'])
    spawn('static_mount', [
        '/opt/ros/humble/lib/tf2_ros/static_transform_publisher',
        '--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
        '--frame-id', 'gimbal_yaw', '--child-frame-id', 'front_mid360'])
    if getattr(opt, 'use_speed_limiter', False):
        levels = ','.join(f'{float(v):.3f}' for v in opt.speed_limit_levels)
        limiter_args = [
            sys.executable, str(ROOT / 'tools/context_speed_limiter.py'), '--ros-args',
            '-r', '__node:=context_speed_limiter',
            '-p', f'levels:=[{levels}]']
        tunables = (
            ('open_clearance', 'speed_open_clearance'),
            ('narrow_clearance', 'speed_narrow_clearance'),
            ('narrow_min_speed', 'speed_narrow_min_speed'),
            ('obstacle_stop', 'speed_obstacle_stop'),
            ('obstacle_margin', 'speed_obstacle_margin'),
            ('obstacle_decel', 'speed_obstacle_decel'),
            ('lat_accel', 'speed_lat_accel'),
            ('recovery_level', 'speed_recovery_level'),
            ('upshift_hold_s', 'speed_upshift_hold'),
            ('accel_rate', 'speed_accel_rate'),
            ('decel_rate', 'speed_decel_rate'),
            ('corridor_half_width', 'speed_corridor_half'),
            ('obstacle_corridor_half_width', 'speed_obstacle_corridor_half'),
            ('lookahead', 'speed_lookahead'),
            ('lateral_warn_range', 'speed_lateral_warn_range'),
            ('lateral_stop_clear', 'speed_lateral_stop_clear'),
            ('policy_floor_fraction', 'speed_policy_floor_fraction'),
            ('policy_target_tau', 'speed_policy_target_tau'),
        )
        for param, attr in tunables:
            limiter_args += ['-p', f'{param}:={float(getattr(opt, attr)):.6f}']
        if getattr(opt, 'speed_policy', ''):
            policy_file = Path(opt.speed_policy).resolve()
            if not policy_file.is_file():
                raise FileNotFoundError(f'speed policy not found: {policy_file}')
            limiter_args += ['-p', f'policy_file:={policy_file}']
        limiter_args += [
            '-p', f'continuous_target:={"true" if getattr(opt, "speed_continuous_target", False) else "false"}',
            '-p', f'policy_temperature:={float(getattr(opt, "speed_policy_temperature", 0.1)):.6f}',
            '-p', f'jerk_limit:={float(getattr(opt, "speed_jerk_limit", 0.0)):.6f}',
        ]
        spawn('context_speed_limiter', limiter_args)
    spawn('fake_vel_transform', [
        ros_exe('fake_vel_transform', 'fake_vel_transform_node'),
        '--ros-args', '-r', '__node:=fake_vel_transform', '--params-file', str(params_file)])
    spawn('chassis_drive', [
        sys.executable, str(ROOT / 'tools/chassis_drive.py'), '--ros-args',
        '-r', '__node:=chassis_drive',
        '-p', 'mode:=spin', '-p', f'spin_rate:={opt.spin_rate}',
        '-p', f'max_total_wz:={opt.max_total_wz}',
        '-p', f'max_linear_speed:={opt.linear_limit}', '-p', 'linear_command_scale:=0.70',
        '-p', 'world_hold:=false',
        '-p', f'freshness_timeout:={opt.freshness_timeout_ms/1000.}'])
    spawn('lidar_axis_controller', [
        sys.executable, str(ROOT / 'tools/lidar_axis_controller.py'), '--ros-args',
        '-r', '__node:=lidar_axis_controller',
        '-p', f'enabled:={"false" if (getattr(opt, "gimbal_hold", False) or float(getattr(opt, "gimbal_search_rate", 0.0) or 0.0) > 0.0) else "true"}',
        '-p', 'target_mode:=tangent',
        '-p', f'max_rate:={opt.axis_max_rate}',
        '-p', f'kd:={opt.axis_kd}',
        '-p', f'damping_source:={opt.axis_damping_source}'])
    remap = ('-r', 'cmd_vel:=cmd_vel_controller')
    spawn('planner_server', [
        ros_exe('nav2_planner', 'planner_server'), '--ros-args',
        '--params-file', str(params_file)])
    spawn('controller_server', [
        ros_exe('nav2_controller', 'controller_server'), '--ros-args',
        '--params-file', str(params_file), *remap])
    spawn('behavior_server', [
        ros_exe('nav2_behaviors', 'behavior_server'), '--ros-args',
        '--params-file', str(params_file), *remap])
    smoother_enabled = os.environ.get('WALL_SMOOTHER', '') == 'minimum_snap'
    if smoother_enabled:
        spawn('smoother_server', [
            ros_exe('nav2_smoother', 'smoother_server'), '--ros-args',
            '--params-file', str(params_file)])
    spawn('velocity_smoother', [
        ros_exe('nav2_velocity_smoother', 'velocity_smoother'), '--ros-args',
        '--params-file', str(params_file),
        '-r', 'cmd_vel:=cmd_vel_controller', '-r', 'cmd_vel_smoothed:=cmd_vel_nav2_result'])
    spawn('bt_navigator', [
        ros_exe('nav2_bt_navigator', 'bt_navigator'), '--ros-args',
        '--params-file', str(params_file), '-r', 'cmd_vel:=cmd_vel_nav2_result'])
    smoother_name = ',smoother_server' if smoother_enabled else ''
    manager_nodes = ('map_server,planner_server,controller_server,behavior_server,'
                     'velocity_smoother,bt_navigator' if localization else
                     'planner_server,controller_server,behavior_server,'
                     'velocity_smoother,bt_navigator') + smoother_name
    spawn('manager', [
        ros_exe('nav2_lifecycle_manager', 'lifecycle_manager'), '--ros-args',
        '-p', 'autostart:=true', '-p', f'node_names:=[{manager_nodes}]'])
    return procs


def stop_nodes(procs):
    for _, p in reversed(procs):
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    deadline = time.monotonic()+4
    for _, p in procs:
        while p.poll() is None and time.monotonic() < deadline:
            time.sleep(.05)
        if p.poll() is None:
            p.kill()
            p.wait()


def query_costmap(node, name):
    client = node.create_client(GetCostmap, f'/{name}/get_costmap')
    if not client.wait_for_service(timeout_sec=2.0):
        return None
    fut = client.call_async(GetCostmap.Request())
    deadline = time.monotonic()+3.0
    while not fut.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    if not fut.done() or fut.result() is None:
        return None
    return fut.result().map


def map_cell_stats(data, width, height, res, origin_x, origin_y, world, path, low_boxes):
    arr = np.asarray(data, dtype=np.int8).reshape(height, width)
    xs = origin_x + (np.arange(width) + .5) * res
    ys = origin_y + (np.arange(height) + .5) * res
    cx, cy = np.meshgrid(xs, ys)
    d = world.distance(cx, cy)
    p = np.asarray(path, float)
    corridor = np.min(np.hypot(cx[None, :, :]-p[:, 0, None, None],
                               cy[None, :, :]-p[:, 1, None, None]), axis=0) <= 1.5
    low_mask = np.zeros_like(corridor)
    for x0, y0, X, Y, h in low_boxes:
        low_mask |= ((cx >= x0-.10) & (cx <= X+.10) & (cy >= y0-.10) & (cy <= Y+.10))
    free = (d > .20) & corridor & ~low_mask
    occupied = arr == 100
    unknown = arr == -1
    out = dict(occupied_cells=int(occupied.sum()),
               unknown_cells=int(unknown.sum()),
               unknown_ratio=float(unknown.mean()),
               unknown_ratio_corridor=float(unknown[corridor].mean()) if corridor.any() else None,
               false_free_occupied_cells=int(np.count_nonzero(occupied & free)),
               wall_cells=int(np.count_nonzero(occupied & (d <= .10) & corridor)))
    for i, (x0, y0, X, Y, h) in enumerate(low_boxes):
        mask = (cx >= x0-.05) & (cx <= X+.05) & (cy >= y0-.05) & (cy <= Y+.05)
        out[f'low_cells_{i}_{int(round(h*1000))}mm'] = int(np.count_nonzero(occupied & mask))
    near = corridor & (d > .20) & ~low_mask & (
        np.min(np.hypot(cx[None,:,:]-p[:,0,None,None], cy[None,:,:]-p[:,1,None,None]),axis=0) <= .9)
    out['near_false_occupied_cells'] = int(np.count_nonzero(occupied & near))
    return out


def costmap_stats(costmap, world, path, low_boxes):
    if costmap is None:
        return dict(costmap_ok=False)
    m = costmap.metadata
    data = np.asarray(costmap.data, dtype=np.uint8).reshape(m.size_y, m.size_x)
    res = m.resolution
    x0, y0 = m.origin.position.x, m.origin.position.y
    xs = x0 + (np.arange(m.size_x) + .5) * res
    ys = y0 + (np.arange(m.size_y) + .5) * res
    cx, cy = np.meshgrid(xs, ys)
    d = world.distance(cx, cy)
    p = np.asarray(path, float)
    corridor = np.min(np.hypot(cx[None, :, :]-p[:, 0, None, None],
                               cy[None, :, :]-p[:, 1, None, None]), axis=0) <= 1.5
    low_mask = np.zeros_like(corridor)
    for x0, y0, X, Y, h in low_boxes:
        low_mask |= ((cx >= x0-.10) & (cx <= X+.10) & (cy >= y0-.10) & (cy <= Y+.10))
    free = (d > .20) & corridor & ~low_mask
    unknown = data == 255
    lethal = data == 254
    out = dict(costmap_ok=True, costmap_size=[int(m.size_x), int(m.size_y)],
               unknown_ratio=float(unknown.mean()),
               unknown_ratio_corridor=float(unknown[corridor].mean()) if corridor.any() else None,
               cost255_cells=int(unknown.sum()),
               lethal_cells=int(lethal.sum()),
               false_free_lethal_cells=int(np.count_nonzero(lethal & free)),
               near_false_lethal_cells=int(np.count_nonzero(lethal & (d > .20) & ~low_mask & (
                   np.min(np.hypot(cx[None,:,:]-p[:,0,None,None], cy[None,:,:]-p[:,1,None,None]),axis=0) <= .9))))
    for i, (x0, y0, X, Y, h) in enumerate(low_boxes):
        mask = (cx >= x0-.05) & (cx <= X+.05) & (cy >= y0-.05) & (cy <= Y+.05)
        out[f'low_lethal_cells_{i}_{int(round(h*1000))}mm'] = int(np.count_nonzero(lethal & mask))
        out[f'low_inscribed_cells_{i}_{int(round(h*1000))}mm'] = int(np.count_nonzero((data >= 253) & (data != 255) & mask))
    return out


def summarize(node, opt, world, path, goal, params_file):
    trace = node.trace
    if not trace:
        return dict(error='no trace')
    t = np.asarray([r['t'] for r in trace])
    speed = np.asarray([r['speed_actual'] for r in trace])
    cmd_speed = np.asarray([r['cmd_speed'] for r in trace])
    wz = np.asarray([r['wz_actual'] for r in trace])
    cmd_wz = np.asarray([r['cmd_wz'] for r in trace])
    clearance = np.asarray([r['clearance'] for r in trace])
    odom_age = np.asarray([r['odom_age_ms'] for r in trace])
    scan_age = np.asarray([r['scan_age_ms'] for r in trace])
    x = np.asarray([r['x'] for r in trace])
    y = np.asarray([r['y'] for r in trace])
    gaxis = np.asarray([r['gimbal_axis_deg'] for r in trace])
    goal_err = np.hypot(x-goal[0], y-goal[1])
    final_err = float(goal_err[-1])
    result_time = None
    result_err = None
    if node.result_trial_t is not None:
        result_time = node.result_trial_t
        idx = int(np.argmin(np.abs(t - result_time)))
        result_err = float(goal_err[idx])
    # axis error against plan or world path tangent
    tangent_err = []
    tangent_track = []
    tangent_track_signed = []
    if node.plan is not None and node.plan.poses:
        plan = np.array([[pp.pose.position.x, pp.pose.position.y] for pp in node.plan.poses])
        ref_path = plan
    else:
        ref_path = path
    tangent_err_steady = []
    for row in trace:
        if row['speed_actual'] < .05:
            continue
        if row.get('plan_tangent_deg') not in (None, ''):
            ref_deg = float(row['plan_tangent_deg'])
        else:
            p = np.array([row['x'], row['y']])
            i = int(np.argmin(np.linalg.norm(ref_path-p, axis=1)))
            a = ref_path[max(0, i-10)]
            b = ref_path[min(len(ref_path)-1, i+10)]
            if np.linalg.norm(b-a) < 1e-6:
                continue
            ref_deg = math.degrees(math.atan2(b[1]-a[1], b[0]-a[0]))
        ang = math.degrees(wrap(math.radians(ref_deg) - math.radians(row['gimbal_axis_deg'])))
        tangent_err.append(abs(ang))
        if row['t'] >= 2.0:
            tangent_err_steady.append(abs(ang))
        if row['t'] >= 2.0 and row['speed_actual'] >= .20:
            tangent_track.append(abs(ang))
            tangent_track_signed.append(ang)
    seglen = np.hypot(np.diff(x), np.diff(y))
    traj_len = float(seglen.sum())
    straight = float(np.linalg.norm(np.array([x[-1], y[-1]]) - np.array([x[0], y[0]])))
    # settled window: last second all cmd zero and speed < .02
    tail = [r for r in trace if t[-1]-r['t'] <= 1.0]
    settled = bool(len(tail) >= 2 and all(r['cmd_speed'] < 1e-6 and r['speed_actual'] < .02 for r in tail))
    # gaps and age
    stamps = [s for _, s in node.odom_stamps]
    gaps = np.diff(stamps)*1000 if len(stamps) > 1 else np.array([])
    max_gap = float(gaps.max()) if len(gaps) else None
    odom_age_max = float(max(node.odom_ages)) if node.odom_ages else None
    scan_age_max = float(max(node.scan_ages)) if node.scan_ages else None
    freshness_rejects = int(sum(a > 125. for a in node.odom_ages))
    loc_ok = bool(max_gap is not None and max_gap <= 125. and odom_age_max <= 125.)
    stale_mask = odom_age > 125.
    stale_zero_mask = stale_mask & (cmd_speed < 1e-6) & (np.abs(cmd_wz) < 1e-6)
    stale_stats = dict(stale_odom_speed_max=None, stale_odom_cmd_speed_max=None,
                       stale_odom_wz_actual_max=None, stale_odom_cmd_wz_max=None)
    if stale_mask.any():
        stale_stats = dict(
            stale_odom_speed_max=float(speed[stale_mask].max()),
            stale_odom_cmd_speed_max=float(cmd_speed[stale_mask].max()),
            stale_odom_wz_actual_max=float(np.max(np.abs(wz[stale_mask]))),
            stale_odom_cmd_wz_max=float(np.max(np.abs(cmd_wz[stale_mask]))))
    fault = None
    if opt.startup_stale_ms > 0:
        fault = (0., opt.startup_stale_ms / 1000.)
    elif opt.stall_ms > 0:
        fault = (opt.stall_at, opt.stall_at + opt.stall_ms / 1000.)
    fault_stats = dict(fault_window_speed_max=None,
                       fault_window_cmd_speed_max=None,
                       fault_window_wz_actual_max=None,
                       fault_window_cmd_wz_max=None,
                       fault_window_odom_age_max_ms=None,
                       fault_window_displacement_m=None,
                       fault_window_frames=0)
    if fault is not None:
        win = (t >= fault[0]) & (t < fault[1])
        if win.any():
            fault_stats = dict(
                fault_window_speed_max=float(speed[win].max()),
                fault_window_cmd_speed_max=float(cmd_speed[win].max()),
                fault_window_wz_actual_max=float(np.max(np.abs(wz[win]))),
                fault_window_cmd_wz_max=float(np.max(np.abs(cmd_wz[win]))),
                fault_window_odom_age_max_ms=float(odom_age[win].max()),
                fault_window_displacement_m=float(np.hypot(
                    x[win][-1] - x[win][0], y[win][-1] - y[win][0])),
                fault_window_frames=int(win.sum()))
    map_cm = query_costmap(node, 'global_costmap')
    local_cm = query_costmap(node, 'local_costmap')
    if False and map_cm is not None:
        m = map_cm.metadata
        arr = np.asarray(map_cm.data, dtype=np.uint8).reshape(m.size_y, m.size_x)
        def win(x, y):
            c = int(math.floor((x-m.origin.position.x)/m.resolution))
            r = int(math.floor((y-m.origin.position.y)/m.resolution))
            return None if not (0 <= r < m.size_y and 0 <= c < m.size_x) else arr[max(0,r-2):r+3, max(0,c-2):c+3].tolist()
        ys, xs = np.where(arr >= 253)
        xs_w = m.origin.position.x + (xs+.5)*m.resolution
        ys_w = m.origin.position.y + (ys+.5)*m.resolution
        near = np.hypot(xs_w, ys_w) < .8
        near_pts = np.c_[xs_w[near], ys_w[near], arr[ys[near], xs[near]]][:20].round(3).tolist()
        marr = None if node.map_msg is None else np.asarray(node.map_msg.data, dtype=np.int8).reshape(node.map_msg.info.height, node.map_msg.info.width)
        mocc = []
        if marr is not None:
            mi = node.map_msg.info
            oy, ox = np.where(marr == 100)
            oxw = mi.origin.position.x + (ox+.5)*mi.resolution
            oyw = mi.origin.position.y + (oy+.5)*mi.resolution
            sel = np.hypot(oxw, oyw) < .8
            d_near = np.hypot(oxw[sel], oyw[sel])
            order = np.argsort(d_near)
            mocc = np.c_[oxw[sel][order], oyw[sel][order], d_near[order]][:30].round(3).tolist()
        print('DEBUG_COSTMAP', dict(size=[m.size_x,m.size_y], origin=[m.origin.position.x,m.origin.position.y],
                                   start=win(0.,0.), goal=win(goal[0],goal[1]),
                                   near_lethal=near_pts, map_occ_near=mocc), flush=True)
    map_stats = {}
    if node.map_msg is not None:
        info = node.map_msg.info
        map_stats = map_cell_stats(node.map_msg.data, info.width, info.height,
                                   info.resolution, info.origin.position.x,
                                   info.origin.position.y, world, path, world.low_boxes)
    cm_stats = costmap_stats(map_cm, world, path, world.low_boxes)
    cm_local = costmap_stats(local_cm, world, path, world.low_boxes)
    min_margin = float(min(node.map_margins)) if node.map_margins else None
    wp_results = list(getattr(node, 'waypoint_results', []))
    wp_total = len(getattr(node, 'waypoints', [])) or 1
    first_goal_at = getattr(node, 'first_goal_sent_at', None) or node.goal_sent_at
    warmup_low_max = [max(v) if v else 0 for v in node.warmup_low_endpoints]
    warmup_low_mean = [float(np.mean(v)) if v else 0. for v in node.warmup_low_endpoints]
    cloud_n = max(1, node.debug_counts['cloud'])
    dts = np.diff(t)
    q_unwrapped = np.unwrap(np.asarray([r['q'] for r in trace], float))
    lidar_unwrapped = np.unwrap(np.asarray([r['lidar_yaw'] for r in trace], float))
    valid_dt = dts > 1e-9
    if valid_dt.any():
        dq = np.diff(q_unwrapped)[valid_dt] / dts[valid_dt]
        dl = np.diff(lidar_unwrapped)[valid_dt] / dts[valid_dt]
        joint_rate_min, joint_rate_max = float(dq.min()), float(dq.max())
        axis_rate_min, axis_rate_max = float(dl.min()), float(dl.max())
    else:
        joint_rate_min = joint_rate_max = axis_rate_min = axis_rate_max = None
    dyn_stats = summarize_dynamic(trace, 0.10)
    if node.world.dynamic is not None and math.isfinite(node.min_dynamic_clearance):
        dyn_stats['min_dynamic_clearance_m'] = float(node.min_dynamic_clearance)
    metrics = dict(
        scene=opt.scene, filter=opt.filter, min_height=opt.min_height,
        dynamic_scenario=getattr(opt, 'dynamic_scenario', 'none'),
        dynamic_collisions=int(getattr(node, 'dynamic_collisions', 0)),
        **dyn_stats,
        spin_rate=opt.spin_rate, max_total_wz=opt.max_total_wz,
        gimbal_max_rate=opt.gimbal_max_rate, axis_max_rate=opt.axis_max_rate,
        plant_translation_gain=opt.plant_translation_gain,
        wheel_scale=opt.wheel_scale, wheel_yaw_drift_per_m=opt.wheel_yaw_drift_per_m,
        wheel_feedback_yaw_scale=opt.wheel_feedback_yaw_scale,
        stall_ms=opt.stall_ms, stall_at=opt.stall_at, startup_stale_ms=opt.startup_stale_ms,
        freshness_timeout_ms=opt.freshness_timeout_ms,
        axis_kd=opt.axis_kd, axis_damping_source=opt.axis_damping_source,
        scan_angle_increment=opt.scan_angle_increment, seed=opt.seed,
        frames=len(trace), duration_s=float(t[-1]),
        warmup_scan_frames=node.warmup_scan_frames,
        warmup_low_endpoint_max=warmup_low_max,
        warmup_low_endpoint_mean=warmup_low_mean,
        cloud_points_mean=float(node.cloud_width_sum / cloud_n),
        cloud_points_max=int(node.cloud_width_max),
        goal_grid_ready=getattr(node, 'goal_grid_ready', True),
        action_status=int(node.status) if node.status is not None else None,
        action_result_s=result_time, action_result_error_m=result_err,
        goal_error_final_m=final_err, settled=settled,
        waypoints_total=wp_total,
        waypoints_succeeded=int(sum(w.get('status') == GoalStatus.STATUS_SUCCEEDED
                                   for w in wp_results)),
        waypoint_statuses=[int(w['status']) for w in wp_results],
        waypoint_errors_m=[float(w['error_m']) for w in wp_results],
        waypoint_leg_s=[w.get('leg_s') for w in wp_results],
        speed_actual_max=float(speed.max()), speed_actual_mean=float(speed.mean()),
        cmd_vel_max=float(cmd_speed.max()), cmd_wz_max=float(np.max(np.abs(cmd_wz))),
        wz_actual_max=float(np.max(np.abs(wz))), wz_actual_mean=float(np.mean(wz)),
        spin_target_reached=bool(np.max(np.abs(wz)) >= abs(opt.spin_rate)-.05) if opt.spin_rate else True,
        min_clearance_m=float(clearance.min()),
        detour_ratio=float(traj_len/straight) if straight > 1e-6 else None,
        gimbal_axis_error95_deg=float(np.percentile(tangent_err, 95)) if tangent_err else None,
        gimbal_axis_error_max_deg=float(np.max(tangent_err)) if tangent_err else None,
        gimbal_axis_error95_steady_deg=float(np.percentile(tangent_err_steady, 95)) if tangent_err_steady else None,
        gimbal_axis_error95_track_deg=float(np.percentile(tangent_track, 95)) if tangent_track else None,
        gimbal_axis_error_mean_track_deg=float(np.mean(tangent_track_signed)) if tangent_track_signed else None,
        gimbal_joint_rate_min=joint_rate_min, gimbal_joint_rate_max=joint_rate_max,
        gimbal_axis_rate_min=axis_rate_min, gimbal_axis_rate_max=axis_rate_max,
        odom_max_gap_ms=max_gap, odom_age_max_ms=odom_age_max,
        startup_first_odom_ms=(None if node.first_odom_after_goal is None or first_goal_at is None
                               else (node.first_odom_after_goal-first_goal_at)*1000),
        scan_age_max_ms=scan_age_max, freshness_reject_frames=freshness_rejects,
        stale_odom_frames=int(stale_mask.sum()),
        stale_odom_zero_cmd_frames=int(stale_zero_mask.sum()),
        **stale_stats,
        **fault_stats,
        localization_pass=bool(loc_ok and node.first_odom_after_goal is not None and
                               first_goal_at is not None and
                               (node.first_odom_after_goal-first_goal_at)*1000 <= 125.),
        map_min_margin_m=min_margin, map_bounds_warnings=node.map_warning_frames,
        **map_stats, **{f'global_{k}': v for k, v in cm_stats.items()},
        **{f'local_{k}': v for k, v in cm_local.items()},
        plan_end_error_m=None if node.plan is None else float(np.linalg.norm(
            np.array([node.plan.poses[-1].pose.position.x,
                      node.plan.poses[-1].pose.position.y])-goal)),
    )
    metrics['dual_lidar'] = bool(getattr(opt, 'dual_lidar', False))
    metrics['gimbal_search_rate'] = float(getattr(opt, 'gimbal_search_rate', 0.0) or 0.0)
    metrics['gimbal_hold'] = bool(getattr(opt, 'gimbal_hold', False))
    metrics['t100_mode'] = getattr(opt, 't100_mode', None) if getattr(opt, 'dual_lidar', False) else None
    metrics['t100_points_mean'] = float(np.mean(node.t100_points)) if node.t100_points else None
    metrics['t100_points_max'] = int(np.max(node.t100_points)) if node.t100_points else None
    dynamic_ok = (getattr(opt, 'dynamic_scenario', 'none') == 'none' or
                  (metrics['dynamic_collisions'] == 0 and
                   metrics['min_dynamic_clearance_m'] is not None and
                   metrics['min_dynamic_clearance_m'] >= 0.10))
    metrics['dynamic_ok'] = bool(dynamic_ok)
    metrics['pass'] = bool(
        metrics['action_status'] == GoalStatus.STATUS_SUCCEEDED and
        metrics['waypoints_succeeded'] == metrics['waypoints_total'] and
        metrics['goal_error_final_m'] <= .15 and metrics['settled'] and
        metrics['min_clearance_m'] >= .05 and
        metrics['speed_actual_max'] <= float(opt.linear_limit) + .05 and
        metrics['localization_pass'] is True and dynamic_ok)
    return metrics


def run(opt):
    out = opt.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out / 'roslog').mkdir()
    os.environ['ROS_LOG_DIR'] = str(out / 'roslog')
    world_file = out / 'world.sdf'
    if getattr(opt, 'dynamic_scenario', 'none') == 'goal':
        probe_world = World(
            opt.scene, world_file, dynamic=None,
            lidar_pitch_offset=getattr(opt, 'lidar_pitch_offset', 0.0))
        raw_distances = getattr(opt, 'waypoint_distances', '')
        distances = ([float(v) for v in raw_distances.split(',') if v.strip()]
                     if raw_distances else [opt.goal_distance])
        if not distances or any(not math.isfinite(d) or d < 0. for d in distances):
            raise ValueError('waypoint distances must be finite and non-negative')
        goal = point_at_distance(probe_world.path, distances[-1])
        dynamic = make_goal_dynamic(opt, goal)
    else:
        dynamic = make_dynamic(opt)
    world = World(opt.scene, world_file, dynamic=dynamic,
                  lidar_pitch_offset=getattr(opt, 'lidar_pitch_offset', 0.0))
    opt.out_scene = str(world_file)
    path = world.path
    localization_map = getattr(opt, 'localization_map', None)
    if localization_map:
        localization_map = Path(localization_map).resolve()
        if not localization_map.is_file():
            raise FileNotFoundError(f'localization map not found: {localization_map}')
        opt.localization_map = str(localization_map)
    params_file = build_params(
        out, opt.min_height, None, opt.slam_min_travel, opt.slam_min_heading,
        opt.scan_angle_increment, nav_profile=opt.nav_profile,
        linear_limit=opt.linear_limit, smoother_accel=opt.smoother_accel,
        terrain_layer=opt.terrain_layer,
        use_speed_limiter=getattr(opt, 'use_speed_limiter', False),
        localization_map=localization_map,
        fake_base_mode=getattr(opt, 'fake_base_mode', 'chassis'),
        backup_plugin=getattr(opt, 'backup_plugin', 'stock'),
        progress_time=getattr(opt, 'progress_time', None),
        progress_radius=getattr(opt, 'progress_radius', None),
        traversal_cost=getattr(opt, 'traversal_cost', None),
        proactive_escape_cost=getattr(opt, 'proactive_escape_cost', None))
    (out / 'scene.json').write_text(json.dumps(
        dict(path=path.tolist(), walls=world.boxes, low_boxes=world.low_boxes,
             dynamic=dynamic, localization_map=str(localization_map) if localization_map else None)))
    procs = []
    node = None
    try:
        procs = launch_nodes(opt, params_file, out)
        rclpy.init(args=[])
        node = FullChain(opt, world, path, params_file)
        manager_log = out / 'manager.log'
        goal_sent = False
        last_trace = -1.
        next_tick = time.monotonic()
        start_wall = time.monotonic()
        node.loop_start_wall = start_wall
        ready_logged = False
        goal_ready_wait = 0
        outer_idx = 0
        while True:
            now = time.monotonic()
            if now < next_tick:
                rclpy.spin_once(node, timeout_sec=0)
                time.sleep(min(.002, max(0., next_tick-now)))
                continue
            rclpy.spin_once(node, timeout_sec=0)
            node.step(TICKS_PER_LOOP)
            next_tick = max(next_tick + LOOP_S, time.monotonic())
            now = time.monotonic()
            outer_idx += 1
            node.publish_joint_motion()
            do_scan = outer_idx % 5 == 0
            if outer_idx % 2 == 0 or do_scan:
                node.publish_odom_tf()
            if do_scan:
                node.publish_scan()
            node.process_action()
            if not goal_sent:
                if any(p.poll() is not None for _, p in procs):
                    dead = [n for n, p in procs if p.poll() is not None]
                    raise RuntimeError(f'child exited before goal: {dead}')
                manager_ok = (manager_log.exists() and
                              'Managed nodes are active' in manager_log.read_text())
                if (node.action.server_is_ready() and manager_ok and
                        node.sim_time >= WARMUP_S and node.map_msg is not None):
                    if not ready_logged:
                        ready_logged = True
                    grid_msg = (node.map_msg if getattr(opt, 'localization_map', None)
                                else node.grid_msg)
                    info = grid_msg.info if grid_msg is not None else None
                    ok = False
                    if info is not None:
                        key = (round(info.origin.position.x, 3), round(info.origin.position.y, 3),
                               info.width, info.height, round(info.resolution, 4))
                        if getattr(node, '_grid_key', None) != key:
                            node._grid_key = key
                            node._grid_key_since = time.monotonic()
                            node._grid_ok_since = None
                        bounds_stable = time.monotonic() - getattr(node, '_grid_key_since', 0.) >= 1.5
                        arr = np.asarray(grid_msg.data, dtype=np.int8).reshape(info.height, info.width)
                        xs = info.origin.position.x + (np.arange(info.width) + .5) * info.resolution
                        ys = info.origin.position.y + (np.arange(info.height) + .5) * info.resolution
                        gx_grid, gy_grid = np.meshgrid(xs, ys)
                        for wx, wy in ([(0., 0.)]
                                       + [tuple(p) for p in node.waypoints]):
                            gx = int(math.floor((wx-info.origin.position.x)/info.resolution))
                            gy = int(math.floor((wy-info.origin.position.y)/info.resolution))
                            if not (0 <= gx < info.width and 0 <= gy < info.height and arr[gy, gx] == 0):
                                ok = False
                                break
                            near = np.hypot(gx_grid-wx, gy_grid-wy) <= .45
                            if np.any(arr[near] == 100):
                                ok = False
                                break
                        else:
                            ok = bool(bounds_stable)
                    if ok:
                        if getattr(node, '_grid_ok_since', None) is None:
                            node._grid_ok_since = time.monotonic()
                        elif time.monotonic() - node._grid_ok_since >= 0.8:
                            node.send_goal()
                            goal_sent = True
                    else:
                        node._grid_ok_since = None
                        if (time.monotonic() - start_wall > 12.0 and
                                grid_msg is not None):
                            # Proceed anyway for degraded filter variants so the
                            # planner rejection and costmap metrics are recorded.
                            node.goal_grid_ready = False
                            node.send_goal()
                            goal_sent = True
                    if not goal_sent and time.monotonic() - start_wall > 18.0:
                        raise RuntimeError('goal/start cell never observed free in global grid')
                if time.monotonic() - start_wall > 20.0:
                    raise RuntimeError('Nav2 graph or map not ready')
                continue
            node.process_action()
            if node.first_odom_after_goal is not None:
                pass
            if node.trial_t - last_trace >= .05:
                node.sample_state(node.trial_t)
                last_trace = node.trial_t
            if node.trial_t > opt.max_trial_s:
                node.done_reason = node.done_reason or 'max_time'
            if node.done_reason is not None:
                if node.done_reason == 'result':
                    if node.result_at is not None and time.monotonic()-node.result_at > 2.0:
                        break
                elif node.done_reason in ('timeout', 'rejected', 'max_time'):
                    if node.done_reason != 'max_time' or node.trial_t > opt.max_trial_s + 1.0:
                        break
            if any(p.poll() is not None for _, p in procs):
                dead = [n for n, p in procs if p.poll() is not None]
                raise RuntimeError(f'child exited during run: {dead}')
            if node.trial_t > opt.max_trial_s + 2.0:
                break
        metrics = summarize(node, opt, world, path, node.goal, params_file)
        trace_file = out / 'trace.csv'
        with trace_file.open('w') as f:
            writer = csv.DictWriter(f, fieldnames=list(node.trace[0].keys()))
            writer.writeheader()
            writer.writerows(node.trace)
        (out / 'summary.json').write_text(json.dumps(metrics, indent=2, default=str)+'\n')
        if node.map_msg is not None:
            mi = node.map_msg.info
            np.savez(out / 'final_map.npz',
                     data=np.asarray(node.map_msg.data, dtype=np.int8).reshape(mi.height, mi.width),
                     origin=np.array([mi.origin.position.x, mi.origin.position.y]),
                     res=mi.resolution)
        print(json.dumps(metrics), flush=True)
        return metrics
    finally:
        if node is not None:
            try:
                if node.handle is not None and node.result_future is not None and not node.result_future.done():
                    node.handle.cancel_goal_async()
                time.sleep(.1)
            except Exception:
                pass
            try:
                node.arena.close()
            except Exception:
                pass
            node.destroy_node()
        stop_nodes(procs)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--scene', default='low_chain',
                    choices=('low_chain', 'obstacle', 'outer', 'inner', 'parallel',
                             'chain_obstacle', 'chain_outer', 'open', 'open_trap',
                             'narrow'))
    ap.add_argument('--dynamic-scenario', default='none',
                    choices=('none', 'crossing', 'headon', 'stop', 'trap', 'goal'))
    ap.add_argument('--goal-block-s', type=float, default=10.0,
                    help='for --dynamic-scenario goal: seconds the obstacle stays on the goal')
    ap.add_argument('--trap-x', type=float, default=-0.78,
                    help='static obstacle center x for --dynamic-scenario trap')
    ap.add_argument('--dynamic-speed', type=float, default=0.6)
    ap.add_argument('--dynamic-start', type=float, default=1.5)
    ap.add_argument('--lidar-pitch-offset', type=float, default=0.0,
                    help='additional single-lidar pitch in degrees (negative tilts downward)')
    ap.add_argument('--dual-lidar', action=argparse.BooleanOptionalAction,
                    default=False,
                    help='fuse the T100 ray cache (from 27sentry_v2) with MID360S')
    ap.add_argument('--t100-cache-dir', type=Path, default=DEFAULT_T100_CACHE,
                    help='directory containing full.npz/boot.npz T100 ray caches')
    ap.add_argument('--t100-mode', choices=('full', 'boot'), default='full',
                    help='T100 bench capture mode template to replay')
    ap.add_argument('--t100-stride', type=int, default=8,
                    help='subsample factor for T100 rays per scan frame')
    ap.add_argument('--near-detector', action=argparse.BooleanOptionalAction,
                    default=False,
                    help='launch lightweight near-field obstacle detector')
    ap.add_argument('--localization-map', default=None,
                    help='prebuilt map.yaml; skip SLAM/grid_margin and use map_server')
    ap.add_argument('--nav-profile', default='current', choices=('current', 'b9', 'release'),
                    help='current production config, b9a4718-style or release-aligned profile')
    ap.add_argument('--linear-limit', type=float, default=None,
                    help='planar speed limit in m/s (b9/release default 0.40, current 0.30)')
    ap.add_argument('--smoother-accel', type=float, default=4.5,
                    help='velocity_smoother accel/decel limit')
    ap.add_argument('--terrain-layer', choices=('on', 'off'), default=None,
                    help='IntensityVoxelLayer + terrain nodes (default on for b9/release)')
    ap.add_argument('--use-speed-limiter', action=argparse.BooleanOptionalAction,
                    default=None,
                    help='insert context_speed_limiter before fake_vel_transform')
    ap.add_argument('--speed-limit-levels', default='0.15,0.3,0.5,0.8,1.2,1.6,2.0',
                    help='comma-separated discrete speed levels in m/s')
    ap.add_argument('--speed-open-clearance', type=float, default=1.5)
    ap.add_argument('--speed-narrow-clearance', type=float, default=0.6)
    ap.add_argument('--speed-narrow-min-speed', type=float, default=0.15)
    ap.add_argument('--speed-obstacle-stop', type=float, default=0.75)
    ap.add_argument('--speed-obstacle-margin', type=float, default=0.45)
    ap.add_argument('--speed-obstacle-decel', type=float, default=1.5)
    ap.add_argument('--speed-lat-accel', type=float, default=1.0)
    ap.add_argument('--speed-recovery-level', type=float, default=0.15)
    ap.add_argument('--speed-upshift-hold', type=float, default=0.5)
    ap.add_argument('--speed-accel-rate', type=float, default=1.0)
    ap.add_argument('--speed-decel-rate', type=float, default=2.0)
    ap.add_argument('--speed-corridor-half', type=float, default=0.55)
    ap.add_argument('--speed-obstacle-corridor-half', type=float, default=0.55,
                    help='lateral half-width for obstacles inside path corridor')
    ap.add_argument('--speed-lookahead', type=float, default=1.2)
    ap.add_argument('--speed-lateral-warn-range', type=float, default=0.0,
                    help='lateral obstacle warning half-width in metres; 0 disables')
    ap.add_argument('--speed-lateral-stop-clear', type=float, default=0.35,
                    help='lateral clearance at which warning cap reaches zero')
    ap.add_argument('--speed-policy-floor-fraction', type=float, default=0.0,
                    help='minimum fraction of safe cap enforced for continuous RL targets')
    ap.add_argument('--speed-policy-target-tau', type=float, default=0.0,
                    help='low-pass time constant for continuous RL target changes')
    ap.add_argument('--speed-policy', default='',
                    help='optional JSON discrete speed policy table')
    ap.add_argument('--speed-continuous-target', action=argparse.BooleanOptionalAction,
                    default=False,
                    help='use continuous softmax Q target in the speed limiter')
    ap.add_argument('--speed-policy-temperature', type=float, default=0.1,
                    help='softmax temperature for continuous Q policy target')
    ap.add_argument('--speed-jerk-limit', type=float, default=0.0,
                    help='acceleration slew limit (m/s^3); 0 disables')
    ap.add_argument('--filter', default='full', choices=('raw', 'cylinder', 'ground', 'full'))
    ap.add_argument('--min-height', type=float, default=-.35)
    ap.add_argument('--spin-rate', type=float, default=3.)
    ap.add_argument('--odom-delay-ms', type=float, default=0.,
                    help='publish odometry/TF pose delayed by this many ms while joint stays current')
    ap.add_argument('--gimbal-hold', action='store_true',
                    help='hold gimbal world yaw (disable tangent lidar aiming, matching real nav)')
    ap.add_argument('--gimbal-search-rate', type=float, default=0.0,
                    help='auto-aim reverse search world yaw rate magnitude (rad/s); '
                         '>0 disables tangent lidar aiming and sweeps negative after goal')
    ap.add_argument('--fake-base-mode', default='chassis', choices=('chassis', 'gimbal'),
                    help='fake_vel_transform base_frame_mode; gimbal keeps Nav2 frame world-held')
    ap.add_argument('--backup-plugin', default='stock', choices=('stock', 'free_space'),
                    help='behavior_server backup plugin for recovery tests')
    ap.add_argument('--progress-time', type=float, default=None,
                    help='override controller progress checker movement_time_allowance')
    ap.add_argument('--progress-radius', type=float, default=None,
                    help='override controller progress checker required_movement_radius')
    ap.add_argument('--traversal-cost', type=float, default=None,
                    help='override Theta* w_traversal_cost')
    ap.add_argument('--proactive-escape-cost', type=float, default=None,
                    help='override controller proactive inflation escape trigger cost')
    ap.add_argument('--max-total-wz', type=float, default=3.)
    ap.add_argument('--gimbal-max-rate', type=float, default=3.)
    ap.add_argument('--gimbal-gain', type=float, default=8.)
    ap.add_argument('--goal-distance', type=float, default=2.4)
    ap.add_argument('--goal-xy', default='',
                    help='optional explicit goal "x,y" in map frame')
    ap.add_argument('--waypoint-distances', default='',
                    help='optional comma-separated path distances for sequential goals')
    ap.add_argument('--max-trial-s', type=float, default=16.)
    ap.add_argument('--goal-timeout-s', type=float, default=14.)
    ap.add_argument('--plant-translation-gain', type=float, default=1.37)
    ap.add_argument('--wheel-scale', type=float, default=1.)
    ap.add_argument('--wheel-yaw-drift-per-m', type=float, default=0.)
    ap.add_argument('--wheel-feedback-scale', type=float, default=1.)
    ap.add_argument('--wheel-feedback-yaw-scale', type=float, default=1.)
    ap.add_argument('--stall-ms', type=float, default=0.)
    ap.add_argument('--stall-at', type=float, default=2.5)
    ap.add_argument('--stall-scan', action='store_true')
    ap.add_argument('--startup-stale-ms', type=float, default=0.)
    ap.add_argument('--freshness-timeout-ms', type=float, default=0.)
    ap.add_argument('--axis-kd', type=float, default=.35)
    ap.add_argument('--axis-max-rate', type=float, default=8.0)
    ap.add_argument('--axis-damping-source', default='joint', choices=('joint', 'axis'))
    ap.add_argument('--scan-angle-increment', type=float, default=None)
    ap.add_argument('--scan-stride', type=int, default=8)
    ap.add_argument('--scan-noise-scale', type=float, default=0.25)
    ap.add_argument('--slam-min-travel', type=float, default=0.1)
    ap.add_argument('--slam-min-heading', type=float, default=0.1)
    ap.add_argument('--seed', type=int, default=42)
    ap.add_argument('--bag', type=Path, required=True)
    ap.add_argument('--publish-raw', action='store_true')
    ap.add_argument('--self-filter-radius', type=float)
    ap.add_argument('--self-filter-ground', type=int)
    args = ap.parse_args()
    if args.linear_limit is None:
        args.linear_limit = 0.40 if args.nav_profile in ('b9', 'release') else 0.30
    if args.terrain_layer is None:
        args.terrain_layer = (args.nav_profile in ('b9', 'release'))
    else:
        args.terrain_layer = (args.terrain_layer == 'on')
    if args.use_speed_limiter is None:
        args.use_speed_limiter = (args.nav_profile == 'release')
    args.speed_limit_levels = [float(v) for v in args.speed_limit_levels.split(',')
                               if v.strip()]
    if args.filter == 'raw':
        args.self_filter_radius, args.self_filter_ground = 0., 0
    elif args.filter == 'cylinder':
        args.self_filter_radius, args.self_filter_ground = .5, 0
    elif args.filter == 'ground':
        args.self_filter_radius, args.self_filter_ground = 0., 1
    else:
        args.self_filter_radius, args.self_filter_ground = .5, 1
    if args.self_filter_radius is None:
        args.self_filter_radius = .5
    if args.self_filter_ground is None:
        args.self_filter_ground = 1
    run(args)
