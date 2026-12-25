#!/usr/bin/env python3
"""Decision-layer simulation: mock Nav2 NavigateToPose server + TF + map paths.

This does NOT run Nav2/MPPI/radar. It replays a robot moving along A* paths
over the real slam map, publishes map->base_footprint, and exposes the same
``navigate_to_pose`` action interface that ``sentry_decision`` uses on the
real stack. It is intended for closed-loop decision tests and manual referee
topic injection while watching Groot2.

Referee input is NOT generated unless ``--auto-referee`` is passed (used by
the automated test): in manual mode publish /referee_state yourself.
"""

import argparse
import csv
import heapq
import math
import os
from pathlib import Path
import threading
import time

os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
for _key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
             'ROS_DISCOVERY_SERVER', 'ROS_NAMESPACE'):
    os.environ.pop(_key, None)

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from example_interfaces.msg import UInt8 as ModeUInt8
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_ros import TransformBroadcaster

try:
    from sentry_decision_msgs.msg import RefereeState
except ImportError:  # pragma: no cover - only when msgs are not built yet
    RefereeState = None


def load_waypoints_csv(path):
    waypoints = []
    with open(path, newline='', encoding='utf-8') as f:
        reader = csv.reader(f)
        for row in reader:
            if len(row) < 8:
                continue
            try:
                waypoints.append(dict(
                    id=int(float(row[0].strip())),
                    x=float(row[1]),
                    y=float(row[2]),
                    qx=float(row[4]),
                    qy=float(row[5]),
                    qz=float(row[6]),
                    qw=float(row[7]),
                ))
            except ValueError:
                continue
    return waypoints


class MapPathPlanner:
    """Grid A* on the real occupancy map with a robot-radius clearance margin."""

    def __init__(self, map_yaml, min_clearance=0.40):
        meta = yaml.safe_load(Path(map_yaml).read_text())
        image_path = Path(map_yaml).parent / meta['image']
        image = np.asarray(Image.open(image_path))
        self.height, self.width = image.shape
        self.resolution = float(meta['resolution'])
        self.origin_x = float(meta['origin'][0])
        self.origin_y = float(meta['origin'][1])
        free = image > 240
        self.clearance = distance_transform_edt(free) * self.resolution
        self.min_clearance = float(min_clearance)
        self.traversable = self.clearance >= self.min_clearance

    def to_cell(self, x, y):
        col = int((x - self.origin_x) / self.resolution)
        row = self.height - 1 - int((y - self.origin_y) / self.resolution)
        return row, col

    def to_world(self, row, col):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (self.height - 1 - row + 0.5) * self.resolution
        return float(x), float(y)

    def _nearest_traversable(self, row, col, max_radius=12):
        if 0 <= row < self.height and 0 <= col < self.width and self.traversable[row, col]:
            return row, col
        best = None
        for radius in range(1, max_radius + 1):
            for dr in range(-radius, radius + 1):
                for dc in (-radius, radius):
                    for r, c in ((row + dr, col + dc), (row + dc, col + dr)):
                        if (0 <= r < self.height and 0 <= c < self.width and
                                self.traversable[r, c]):
                            d = (r - row) ** 2 + (c - col) ** 2
                            if best is None or d < best[0]:
                                best = (d, r, c)
            if best is not None:
                return best[1], best[2]
        return None

    def plan(self, start_xy, goal_xy):
        r0, c0 = self.to_cell(*start_xy)
        r1, c1 = self.to_cell(*goal_xy)
        start = self._nearest_traversable(r0, c0)
        goal = self._nearest_traversable(r1, c1)
        if start is None or goal is None:
            return None
        r0, c0 = start
        r1, c1 = goal
        if (r0, c0) == (r1, c1):
            return [self.to_world(r1, c1)]
        dirs = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.41421356), (-1, 1, 1.41421356),
                (1, -1, 1.41421356), (1, 1, 1.41421356))
        pq = [(0.0, 0.0, r0, c0)]
        cost = {(r0, c0): 0.0}
        parent = {}
        found = False
        while pq:
            _, g, row, col = heapq.heappop(pq)
            if (row, col) == (r1, c1):
                found = True
                break
            if g > cost.get((row, col), 1e18):
                continue
            for dr, dc, step_cost in dirs:
                nr, nc = row + dr, col + dc
                if not (0 <= nr < self.height and 0 <= nc < self.width):
                    continue
                if not self.traversable[nr, nc]:
                    continue
                ng = g + step_cost
                if ng < cost.get((nr, nc), 1e18):
                    cost[(nr, nc)] = ng
                    parent[(nr, nc)] = (row, col)
                    h = math.hypot(nr - r1, nc - c1)
                    heapq.heappush(pq, (ng + h, ng, nr, nc))
        if not found:
            return None
        cells = [(r1, c1)]
        while cells[-1] in parent:
            cells.append(parent[cells[-1]])
        cells.reverse()
        points = [self.to_world(r, c) for r, c in cells]
        return self._simplify(points)

    def _line_clear(self, a, b):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(dist / 0.05)))
        for i in range(n + 1):
            ratio = i / n
            x = a[0] + (b[0] - a[0]) * ratio
            y = a[1] + (b[1] - a[1]) * ratio
            row, col = self.to_cell(x, y)
            if not (0 <= row < self.height and 0 <= col < self.width):
                return False
            if self.clearance[row, col] < self.min_clearance - 1e-6:
                return False
        return True

    def _simplify(self, points):
        if len(points) <= 2:
            return points
        out = [points[0]]
        i = 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1 and not self._line_clear(points[i], points[j]):
                j -= 1
            out.append(points[j])
            i = j
        return out


class MockNavSim(Node):
    def __init__(self, map_yaml, waypoint_file, start_xy=None, speed=4.0,
                 min_clearance=0.40, auto_referee=False, auto_goal_blocked=False):
        super().__init__('mock_nav2_sim')
        self.planner = MapPathPlanner(map_yaml, min_clearance=min_clearance)
        self.waypoints = load_waypoints_csv(waypoint_file)
        if not self.waypoints:
            raise RuntimeError(f'no waypoints in {waypoint_file}')
        if start_xy is None:
            start = self.waypoints[-1]  # last waypoint (defend_region in sim_test.csv)
            start_xy = (start['x'], start['y'])
        self._lock = threading.Lock()
        self._x, self._y = float(start_xy[0]), float(start_xy[1])
        self._yaw = 0.0
        self._speed = float(speed)
        self._spin_rate = 3.0
        self._spin_target = 3.0
        self._spin_mode = 2
        self._spin_mode_events = []
        self._spin_accel = 4.0
        self._spin_decel = 6.0
        self._last_spin_update = time.monotonic()
        self._generation = 0
        self._goals = []
        self._goal_events = []
        self._paused_by_topic = False
        self._goal_blocked_override = None
        self._auto_referee = bool(auto_referee)
        self._referee_state = None
        self._referee_paused = False
        self._decision_state = 'UNKNOWN'
        self._decision_region = 'UNKNOWN'
        self._decision_blocked = False
        self._state_history = []
        self._blocked_enabled = bool(auto_goal_blocked)

        self._tf_broadcaster = TransformBroadcaster(self)
        self._create_groups()
        self._action_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._action_group,
        )
        self.create_subscription(
            Bool, '/goal_blocked', self._on_goal_blocked_topic, 10,
            callback_group=self._io_group)
        self.create_subscription(
            String, '/decision/state', self._on_state, 10,
            callback_group=self._io_group)
        self.create_subscription(
            String, '/decision/current_region', self._on_region, 10,
            callback_group=self._io_group)
        self.create_subscription(
            Bool, '/decision/goal_blocked', self._on_decision_blocked, 10,
            callback_group=self._io_group)

        self._blocked_pub = self.create_publisher(Bool, '/goal_blocked', 10)
        self._spin_mode_sub = self.create_subscription(
            ModeUInt8, '/cmd_mode_request', self._on_cmd_mode_request, 10,
            callback_group=self._io_group)
        self._chassis_obs_pub = self.create_publisher(
            Float64MultiArray, '/chassis_observation', 10)
        self._motion_pub = self.create_publisher(Twist, '/serial/robot_motion', 10)
        self._referee_pub = None
        if RefereeState is not None and self._auto_referee:
            self._referee_pub = self.create_publisher(RefereeState, '/referee_state', 10)
        else:
            self._referee_pub = self.create_publisher(RefereeState, '/referee_state', 10) \
                if RefereeState is not None else None

        self._tf_timer = self.create_timer(
            0.05, self._publish_tf, callback_group=self._io_group)
        self._referee_timer = self.create_timer(
            0.05, self._publish_referee, callback_group=self._io_group)
        self._blocked_timer = self.create_timer(
            0.10, self._publish_goal_blocked, callback_group=self._io_group)
        self._spin_timer = self.create_timer(
            0.05, self._update_spin, callback_group=self._io_group)

    def _create_groups(self):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        self._action_group = ReentrantCallbackGroup()
        self._io_group = MutuallyExclusiveCallbackGroup()

    # ------------------------------------------------------------------
    # External control / observation (safe to call from the test thread)
    # ------------------------------------------------------------------
    def set_referee(self, hp, zone_status, is_defence=False, is_attack=False):
        with self._lock:
            self._referee_state = dict(
                hp=float(hp), zone_status=bool(zone_status),
                is_defence=bool(is_defence), is_attack=bool(is_attack),
                started=time.monotonic())
        if self._referee_pub is not None:
            self._publish_referee()

    def set_goal_blocked(self, blocked):
        with self._lock:
            self._goal_blocked_override = bool(blocked)
        self._publish_goal_blocked()

    def pause_referee(self, paused):
        with self._lock:
            self._referee_paused = bool(paused)

    def pose(self):
        with self._lock:
            return self._x, self._y, self._yaw

    def snapshot(self):
        with self._lock:
            return dict(
                x=self._x, y=self._y, yaw=self._yaw,
                goals=[dict(goal) for goal in self._goals],
                goals_count=len(self._goals),
                decision_state=self._decision_state,
                current_region=self._decision_region,
                decision_blocked=self._decision_blocked,
                spin_rate=self._spin_rate,
                spin_target=self._spin_target,
                spin_mode=self._spin_mode,
                spin_mode_events=[dict(item) for item in self._spin_mode_events],
                state_history=[dict(item) for item in self._state_history],
            )

    def goals(self):
        with self._lock:
            return [dict(goal) for goal in self._goals]

    def current_state(self):
        with self._lock:
            return self._decision_state

    def current_region(self):
        with self._lock:
            return self._decision_region

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _on_goal_blocked_topic(self, msg):
        with self._lock:
            self._paused_by_topic = bool(msg.data)

    def _on_cmd_mode_request(self, msg):
        with self._lock:
            mode = int(msg.data)
            if mode == 4:
                target = 8.0
            elif mode == 2:
                target = 3.0
            else:
                target = 0.0
            if mode != self._spin_mode or target != self._spin_target:
                self._spin_mode = mode
                self._spin_target = target
                self._spin_mode_events.append(
                    dict(t=time.monotonic(), mode=mode, target=target))
                self.get_logger().info(
                    f'模拟固件收到 tracking={mode}，目标小陀螺 {target:.1f} rad/s')

    def _update_spin(self):
        now = time.monotonic()
        with self._lock:
            dt = min(0.1, max(0.0, now - self._last_spin_update))
            self._last_spin_update = now
            rate = self._spin_rate
            target = self._spin_target
            if rate < target:
                rate = min(target, rate + self._spin_accel * dt)
            elif rate > target:
                rate = max(target, rate - self._spin_decel * dt)
            self._spin_rate = rate
            mode = self._spin_mode
        obs = Float64MultiArray()
        obs.data = [0.0] * 12
        obs.data[1] = float(rate)
        self._chassis_obs_pub.publish(obs)
        motion = Twist()
        motion.angular.z = float(rate)
        self._motion_pub.publish(motion)

    def _on_state(self, msg):
        changed = False
        with self._lock:
            if msg.data != self._decision_state:
                changed = True
                self._decision_state = msg.data
                self._state_history.append(
                    dict(t=time.monotonic(), kind='state', value=msg.data))
        if changed:
            self.get_logger().info(f'[decision] state -> {msg.data}')

    def _on_region(self, msg):
        changed = False
        with self._lock:
            if msg.data != self._decision_region:
                changed = True
                self._decision_region = msg.data
                self._state_history.append(
                    dict(t=time.monotonic(), kind='region', value=msg.data))
        if changed:
            self.get_logger().info(f'[decision] region -> {msg.data}')

    def _on_decision_blocked(self, msg):
        with self._lock:
            self._decision_blocked = bool(msg.data)

    def _publish_tf(self):
        with self._lock:
            x, y, yaw = self._x, self._y, self._yaw
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = 'base_footprint'
        msg.transform.translation.x = float(x)
        msg.transform.translation.y = float(y)
        msg.transform.translation.z = 0.0
        msg.transform.rotation.z = math.sin(yaw / 2.0)
        msg.transform.rotation.w = math.cos(yaw / 2.0)
        self._tf_broadcaster.sendTransform(msg)

    def _publish_referee(self):
        if self._referee_pub is None:
            return
        with self._lock:
            if self._referee_state is None or self._referee_paused:
                return
            state = dict(self._referee_state)
        msg = RefereeState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.hp = state['hp']
        msg.zone_status = state['zone_status']
        msg.is_defence = state['is_defence']
        msg.is_attack = state['is_attack']
        self._referee_pub.publish(msg)

    def _publish_goal_blocked(self):
        with self._lock:
            override = self._goal_blocked_override
        if override is not None and self._blocked_enabled:
            msg = Bool()
            msg.data = bool(override)
            self._blocked_pub.publish(msg)

    def _goal_callback(self, goal_request):
        pose = goal_request.pose.pose.position
        self.get_logger().info(
            f'收到 NavigateToPose 请求: ({pose.x:.2f}, {pose.y:.2f})')
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        self.get_logger().info('收到取消当前导航目标的请求')
        return CancelResponse.ACCEPT

    # ------------------------------------------------------------------
    # Motion
    # ------------------------------------------------------------------
    def _start_goal_record(self, goal_handle, gx, gy):
        with self._lock:
            self._generation += 1
            generation = self._generation
            record = dict(
                id=generation, x=float(gx), y=float(gy),
                t=time.monotonic(), status='active', t_end=None,
                spin_rate_at_start=self._spin_rate,
                spin_mode_at_start=self._spin_mode)
            self._goals.append(record)
            self._goal_events.append(('start', generation, time.monotonic()))
            return generation, record

    def _finish_goal_record(self, record, status):
        with self._lock:
            record['status'] = status
            record['t_end'] = time.monotonic()
            self._goal_events.append((status, record['id'], time.monotonic()))

    def _execute_callback(self, goal_handle):
        goal = goal_handle.request.pose
        gx = float(goal.pose.position.x)
        gy = float(goal.pose.position.y)
        with self._lock:
            start_x, start_y = self._x, self._y
        path = self.planner.plan((start_x, start_y), (gx, gy))
        if path is None:
            self.get_logger().error(
                f'无法在静态地图上规划到 ({gx:.2f}, {gy:.2f}) 的路径')
            goal_handle.abort()
            return NavigateToPose.Result()

        generation, record = self._start_goal_record(goal_handle, gx, gy)
        self.get_logger().info(
            f'开始执行导航目标 #{generation}: ({start_x:.2f}, {start_y:.2f}) -> '
            f'({gx:.2f}, {gy:.2f}), 路径 {len(path)} 段')
        remaining = self._path_length_from_current(path)
        last_feedback = 0.0
        last_step = time.monotonic()
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self._finish_goal_record(record, 'canceled')
                goal_handle.canceled()
                self.get_logger().info(f'目标 #{generation} 已取消')
                return NavigateToPose.Result()
            with self._lock:
                preempted = generation != self._generation
                paused = self._paused_by_topic or self._goal_blocked_override or (
                    self._decision_blocked)
                x, y, yaw = self._x, self._y, self._yaw
            if preempted:
                self._finish_goal_record(record, 'preempted')
                goal_handle.abort()
                return NavigateToPose.Result()
            now = time.monotonic()
            dt = min(0.05, max(0.0, now - last_step))
            last_step = now
            if paused:
                time.sleep(0.02)
                continue
            path, remaining = self._advance_along_path(path, remaining, x, y, dt)
            with self._lock:
                preempted = generation != self._generation
                arrived = (not preempted) and remaining <= 1e-4
                if arrived:
                    self._x, self._y = gx, gy
            if preempted:
                self._finish_goal_record(record, 'preempted')
                goal_handle.abort()
                return NavigateToPose.Result()
            if arrived:
                self._finish_goal_record(record, 'succeeded')
                goal_handle.succeed()
                self.get_logger().info(f'目标 #{generation} 到达')
                return NavigateToPose.Result()
            if now - last_feedback >= 0.2:
                feedback = NavigateToPose.Feedback()
                feedback.distance_remaining = float(remaining)
                goal_handle.publish_feedback(feedback)
                last_feedback = now
            time.sleep(0.02)
        return NavigateToPose.Result()

    def _path_length_from_current(self, path):
        x, y, _ = self.pose()
        return self._remaining_length(path, x, y)

    @staticmethod
    def _remaining_length(path, x, y):
        if not path:
            return 0.0
        total = math.hypot(path[0][0] - x, path[0][1] - y)
        for a, b in zip(path[:-1], path[1:]):
            total += math.hypot(b[0] - a[0], b[1] - a[1])
        return total

    def _advance_along_path(self, path, remaining, x, y, dt):
        """Move up to speed*dt along path, updating self._x/y/yaw."""
        budget = self._speed * dt
        if budget <= 0.0 or not path:
            return path, remaining
        while budget > 1e-9 and path:
            tx, ty = path[0]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist <= 1e-6:
                path = path[1:]
                continue
            if dist <= budget:
                x, y = tx, ty
                budget -= dist
                path = path[1:]
                if not path:
                    with self._lock:
                        self._x, self._y = x, y
                    return path, 0.0
                continue
            ratio = budget / dist
            x += dx * ratio
            y += dy * ratio
            yaw = math.atan2(dy, dx)
            budget = 0.0
            with self._lock:
                self._x, self._y, self._yaw = x, y, yaw
            remaining = self._remaining_length(path, x, y)
            return path, remaining
        with self._lock:
            self._x, self._y = x, y
        remaining = self._remaining_length(path, x, y)
        return path, remaining


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-yaml', default='/home/whiper/maps/slam_20261219-151100/map.yaml')
    parser.add_argument('--waypoint-file',
                        default='/home/whiper/maps/slam_20261219-151100/sim_test.csv')
    parser.add_argument('--start-xy', default='', help='start x,y (default: last waypoint)')
    parser.add_argument('--speed', type=float, default=4.0)
    parser.add_argument('--min-clearance', type=float, default=0.40)
    args = parser.parse_args()
    start_xy = None
    if args.start_xy.strip():
        parts = [float(v) for v in args.start_xy.split(',')]
        start_xy = (parts[0], parts[1])

    rclpy.init()
    node = MockNavSim(
        args.map_yaml, args.waypoint_file, start_xy=start_xy,
        speed=args.speed, min_clearance=args.min_clearance,
        auto_referee=False, auto_goal_blocked=False)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        print('Mock Nav2 sim running. Publish referee state manually on /referee_state,', flush=True)
        print('or publish /goal_blocked to pause navigation. Ctrl-C to stop.', flush=True)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
