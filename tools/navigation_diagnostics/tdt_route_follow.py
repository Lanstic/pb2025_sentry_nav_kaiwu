#!/usr/bin/env python3
"""Continuously follow a precomputed smooth map-frame route via FollowPath.

The route CSV contains dense x,y points (map frame) produced by a TDT-nav-kit
style planner (A* front-end + MinimumSnap/SFC trajectory through every original
waypoint in optimized order). This node does NOT publish /cmd_vel or /cmd_shoot:
it sends the path to Nav2 controller_server's FollowPath action and republishes
the same path on /plan so context_speed_limiter sees the route corridor.

Usage:
  python3 tdt_route_follow.py $HOME/maps/b105/wp_save_smooth_route.csv
"""
import argparse
import csv
import math
import signal
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath


def load_route(path):
    pts = []
    with open(path, newline='', encoding='utf-8') as f:
        reader = csv.reader(f)
        x_idx, y_idx = 0, 1
        for row in reader:
            if not row or row[0].strip().startswith('#'):
                continue
            cells = [c.strip() for c in row]
            if not cells or not cells[0]:
                continue
            low = [c.lower() for c in cells]
            if 'x' in low and 'y' in low:
                x_idx, y_idx = low.index('x'), low.index('y')
                continue
            try:
                x, y = float(cells[x_idx]), float(cells[y_idx])
            except (ValueError, IndexError):
                continue
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            if not pts or math.hypot(x - pts[-1][0], y - pts[-1][1]) > 1e-5:
                pts.append((x, y))
    return pts


def polyline_length(pts):
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(len(pts) - 1))


def build_path(pts, frame_id, stamp):
    path = Path()
    path.header.frame_id = frame_id
    path.header.stamp = stamp
    n = len(pts)
    for i, (x, y) in enumerate(pts):
        if i + 1 < n:
            dx, dy = pts[i + 1][0] - x, pts[i + 1][1] - y
        else:
            dx, dy = x - pts[i - 1][0], y - pts[i - 1][1]
        yaw = math.atan2(dy, dx) if (dx or dy) else 0.0
        ps = PoseStamped()
        ps.header.frame_id = frame_id
        ps.header.stamp = stamp
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.position.z = 0.0
        ps.pose.orientation.z = math.sin(yaw * 0.5)
        ps.pose.orientation.w = math.cos(yaw * 0.5)
        path.poses.append(ps)
    return path


class RouteFollower(Node):
    def __init__(self, pts, args):
        super().__init__('tdt_route_follow')
        self.pts = list(pts)
        self.frame_id = args.frame_id
        self.plan_topic = args.plan_topic
        self.action_name = args.action
        self.controller_id = args.controller_id
        self.goal_checker_id = args.goal_checker_id
        self.plan_period = 1.0 / max(0.2, float(args.plan_publish_hz))
        self.goal_timeout = float(args.goal_timeout)
        self.last_plan = 0.0
        self.plan_pub = self.create_publisher(Path, self.plan_topic, 10)
        self.client = ActionClient(self, FollowPath, self.action_name)
        self.goal_handle = None
        self.finished = False
        self.tf_buffer = None
        self.tf_listener = None
        self.record_file = None
        self.record_writer = None
        self.record_count = 0
        self.last_cmd = None
        if args.record_csv:
            self.record_file = open(args.record_csv, 'w', newline='', encoding='utf-8')
            self.record_writer = csv.writer(self.record_file)
            self.record_writer.writerow(['wall', 'x', 'y', 'yaw', 'cmd_vx', 'cmd_vy', 'cmd_wz'])
        if args.auto_direction or args.reverse or args.record_csv:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(
            Twist, '/cmd_vel_speed_limited', self._on_cmd, 10)
        self.get_logger().info(
            'route points=%d length=%.2fm frame=%s -> action=%s plan=%s' % (
                len(self.pts), polyline_length(self.pts), self.frame_id,
                self.action_name, self.plan_topic))

    def _publish_plan(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_plan < self.plan_period:
            return
        self.last_plan = now
        self.plan_pub.publish(build_path(
            self.pts, self.frame_id, self.get_clock().now().to_msg()))

    def _on_cmd(self, msg):
        self.last_cmd = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

    def _record_pose(self):
        if self.record_writer is None or self.tf_buffer is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(
                self.frame_id, 'base_footprint', rclpy.time.Time())
        except Exception:
            return
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        vx, vy, wz = self.last_cmd if self.last_cmd else (0.0, 0.0, 0.0)
        self.record_writer.writerow([
            f'{time.time():.3f}', f'{tr.x:.5f}', f'{tr.y:.5f}', f'{yaw:.5f}',
            f'{vx:.4f}', f'{vy:.4f}', f'{wz:.4f}'])
        self.record_count += 1
        if self.record_count % 10 == 0:
            self.record_file.flush()

    def _lookup_robot_xy(self):
        if self.tf_buffer is None:
            return None
        for _ in range(20):
            try:
                t = self.tf_buffer.lookup_transform(
                    self.frame_id, 'base_footprint', rclpy.time.Time())
                return (float(t.transform.translation.x), float(t.transform.translation.y))
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
        return None

    def maybe_adjust_direction(self, reverse, auto_direction):
        if reverse:
            self.pts.reverse()
            self.get_logger().info('route reversed explicitly')
            return
        if not auto_direction:
            return
        xy = self._lookup_robot_xy()
        if xy is None:
            self.get_logger().warn('auto-direction: current pose unavailable; keep file order')
            return
        d0 = math.hypot(xy[0] - self.pts[0][0], xy[1] - self.pts[0][1])
        d1 = math.hypot(xy[0] - self.pts[-1][0], xy[1] - self.pts[-1][1])
        self.get_logger().info(
            'auto-direction: robot (%.2f, %.2f) d_start=%.2f d_end=%.2f' % (xy[0], xy[1], d0, d1))
        if d1 + 0.2 < d0:
            self.pts.reverse()
            self.get_logger().info('auto-direction: reversed route (start from previous end)')

    def on_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            'feedback distance_to_goal=%.2f speed=%.2f' % (fb.distance_to_goal, fb.speed))

    def run(self):
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('NO_FOLLOW_PATH_SERVER %s' % self.action_name)
            return 2
        self._publish_plan(force=True)
        goal = FollowPath.Goal()
        # Zero stamp makes Nav2 transform the long FollowPath goal with the
        # latest TF each cycle instead of a timestamp that expires from the
        # 10 s TF cache during a long run.
        goal.path = build_path(self.pts, self.frame_id, rclpy.time.Time().to_msg())
        goal.controller_id = self.controller_id
        goal.goal_checker_id = self.goal_checker_id
        send_future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        while rclpy.ok() and not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            self._publish_plan()
            self._record_pose()
        if not send_future.done():
            self.get_logger().error('SEND_TIMEOUT')
            return 3
        self.goal_handle = send_future.result()
        if self.goal_handle is None or not self.goal_handle.accepted:
            self.get_logger().error('GOAL_REJECTED')
            return 4
        self.get_logger().info('GOAL_ACCEPTED')
        result_future = self.goal_handle.get_result_async()
        t0 = time.monotonic()
        while rclpy.ok() and not result_future.done():
            if time.monotonic() - t0 > self.goal_timeout:
                self.get_logger().error('GOAL_TIMEOUT %.1fs; canceling' % self.goal_timeout)
                self.goal_handle.cancel_goal_async()
                return 5
            rclpy.spin_once(self, timeout_sec=0.05)
            self._publish_plan()
            self._record_pose()
        if not result_future.done():
            return 6
        status = int(result_future.result().status)
        elapsed = time.monotonic() - t0
        names = {
            int(GoalStatus.STATUS_SUCCEEDED): 'SUCCEEDED',
            int(GoalStatus.STATUS_CANCELED): 'CANCELED',
            int(GoalStatus.STATUS_ABORTED): 'ABORTED',
            int(GoalStatus.STATUS_EXECUTING): 'EXECUTING',
        }
        self.get_logger().info(
            'RESULT status=%d (%s) elapsed=%.2fs' % (
                status, names.get(status, 'UNKNOWN'), elapsed))
        self.finished = True
        if self.record_file is not None:
            self.record_file.flush()
            self.get_logger().info('recorded pose samples=%d' % self.record_count)
        return 0 if status == int(GoalStatus.STATUS_SUCCEEDED) else 7

    def cancel(self):
        if self.goal_handle is not None and not self.finished:
            try:
                self.get_logger().warn('canceling active FollowPath goal')
                self.goal_handle.cancel_goal_async()
                t0 = time.monotonic()
                while rclpy.ok() and time.monotonic() - t0 < 1.0:
                    rclpy.spin_once(self, timeout_sec=0.05)
            except Exception as exc:
                self.get_logger().warn('cancel failed: %s' % exc)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('route_file')
    ap.add_argument('--frame-id', default='map')
    ap.add_argument('--plan-topic', default='/plan')
    ap.add_argument('--action', default='/follow_path')
    ap.add_argument('--controller-id', default='FollowPath')
    ap.add_argument('--goal-checker-id', default='general_goal_checker')
    ap.add_argument('--plan-publish-hz', type=float, default=2.0)
    ap.add_argument('--goal-timeout', type=float, default=180.0)
    ap.add_argument('--record-csv', default='', help='optional CSV path for TF pose + speed limiter command samples')
    ap.add_argument('--reverse', action='store_true', help='reverse route order')
    ap.add_argument('--no-auto-direction', dest='auto_direction', action='store_false',
                    default=True, help='do not choose direction by current robot pose')
    args = ap.parse_args(argv)
    pts = load_route(args.route_file)
    if len(pts) < 2:
        print('invalid route file: %s' % args.route_file, file=sys.stderr)
        return 2
    rclpy.init()
    node = RouteFollower(pts, args)
    stopping = False
    def on_signal(signum, frame):
        nonlocal stopping
        stopping = True
    prev = {s: signal.signal(s, on_signal) for s in (signal.SIGINT, signal.SIGTERM)}
    code = 1
    try:
        node.maybe_adjust_direction(args.reverse, args.auto_direction)
        node._publish_plan(force=True)
        code = node.run()
    finally:
        if stopping:
            node.cancel()
        if node.record_file is not None:
            node.record_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for s, h in prev.items():
            signal.signal(s, h)
    return code


if __name__ == '__main__':
    sys.exit(main())
