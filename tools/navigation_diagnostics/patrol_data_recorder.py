#!/usr/bin/env python3
"""High-rate live recorder for patrol-search + navigation data collection.

Records a 50 Hz aligned CSV of robot pose, planned-path tracking metrics,
the full velocity command chain, chassis/gimbal state, auto-aim search state,
and decision state, plus JSONL snapshots of /plan, /goal_pose and Nav2 action
status.  Intended to run in the background while the robot is driven manually
or by sentry_decision, and to wait safely if navigation is not started yet.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from example_interfaces.msg import UInt8 as ExampleUInt8
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float64MultiArray, String, UInt8
from tf2_ros import Buffer, TransformListener


FIELDS = [
    't_ros', 't_mono',
    'pose_x', 'pose_y', 'pose_yaw',
    'odom_x', 'odom_y', 'odom_vx', 'odom_vy', 'odom_wz',
    'cmd_nav_vx', 'cmd_nav_vy', 'cmd_nav_wz',
    'cmd_limit_vx', 'cmd_limit_vy', 'cmd_limit_wz',
    'cmd_raw_vx', 'cmd_raw_vy', 'cmd_raw_wz',
    'cmd_final_vx', 'cmd_final_vy', 'cmd_final_wz',
    'cmd_controller_vx', 'cmd_controller_vy', 'cmd_controller_wz',
    'obs_chassis_yaw', 'obs_chassis_rate', 'obs_gimbal_yaw', 'obs_gimbal_rate',
    'obs_joint_yaw', 'obs_joint_rate', 'obs_wheel_vx', 'obs_wheel_vy',
    'obs_wheel_wz', 'obs_cmd_wz', 'obs_tracking', 'obs_age_ms',
    'gimbal_yaw', 'gimbal_pitch', 'gimbal_joint_yaw', 'gimbal_joint_yaw_set',
    'motion_vx', 'motion_vy', 'motion_wz',
    'decision_state', 'decision_region', 'autoaim_enable', 'autoaim_engaged_cmd',
    'autoaim_enabled', 'autoaim_control', 'autoaim_search', 'autoaim_target',
    'autoaim_engaged_status', 'autoaim_plan_yaw', 'autoaim_plan_pitch',
    'autoaim_yaw_err_deg', 'autoaim_pitch_err_deg', 'autoaim_raw_detections',
    'cmd_mode', 'spin_mode', 'goal_blocked', 'decision_goal_blocked',
    'escape_active',
    'path_age_s', 'path_crosstrack_m', 'path_remaining_m', 'path_heading_err_deg',
]


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def stamp_of(node):
    return node.get_clock().now().nanoseconds * 1e-9


def yaw_of_q(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def fmt(value):
    if value is None:
        return ''
    if isinstance(value, bool):
        return '1' if value else '0'
    if isinstance(value, float):
        if not math.isfinite(value):
            return 'nan'
        return f'{value:.6f}'
    return str(value)


class PatrolDataRecorder(Node):
    def __init__(self, out_dir, rate_hz):
        super().__init__('patrol_data_recorder')
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = self.out_dir / 'state.csv'
        self.csv_file = open(self.csv_path, 'w', encoding='utf-8', buffering=1)
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=FIELDS)
        self.csv_writer.writeheader()
        self.paths_file = open(self.out_dir / 'paths.jsonl', 'a', encoding='utf-8', buffering=1)
        self.goals_file = open(self.out_dir / 'goals.jsonl', 'a', encoding='utf-8', buffering=1)
        self.actions_file = open(self.out_dir / 'actions.jsonl', 'a', encoding='utf-8', buffering=1)

        self.qos = QoSProfile(
            depth=100, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        self.latest = {}
        self.latest_path = None
        self.latest_path_t = None
        self.path_points = None
        self.latest_path_frame = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._subs = []
        self._setup_subscriptions()
        self.create_timer(1.0 / max(1.0, rate_hz), self.write_row)
        self.first_data_t = time.monotonic()
        self._log('recorder ready: %s' % self.out_dir)

    def _log(self, msg):
        self.get_logger().info(msg)

    def _sub(self, msg_type, topic, callback):
        sub = self.create_subscription(msg_type, topic, callback, self.qos)
        self._subs.append(sub)

    def _twist_cb(self, key):
        def cb(msg):
            self.latest[key + '_vx'] = float(msg.linear.x)
            self.latest[key + '_vy'] = float(msg.linear.y)
            self.latest[key + '_wz'] = float(msg.angular.z)
        return cb

    def _path_cb(self, topic, keep_for_metrics=False):
        def cb(msg):
            t = stamp_of(self)
            pts = [[float(p.pose.position.x), float(p.pose.position.y),
                    yaw_of_q(p.pose.orientation)] for p in msg.poses]
            rec = {'t': t, 'topic': topic,
                   'frame_id': msg.header.frame_id, 'poses': pts}
            self.paths_file.write(json.dumps(rec, separators=(',', ':')) + '\n')
            if keep_for_metrics and len(pts) >= 2:
                self.latest_path = msg
                self.latest_path_t = t
                self.path_points = pts
                self.latest_path_frame = msg.header.frame_id
        return cb

    def _setup_subscriptions(self):
        for topic in ('/cmd_vel_nav2_result', '/cmd_vel_speed_limited',
                      '/cmd_vel_raw', '/cmd_vel', '/cmd_vel_controller',
                      '/cmd_vel_teleop'):
            key = 'cmd_' + topic.replace('/cmd_vel_', '').replace('/cmd_vel', 'final')
            key = {'cmd_teleop': 'cmd_teleop'}.get(key, key)
            # Explicit stable names for the command chain.
            if topic == '/cmd_vel_nav2_result':
                key = 'cmd_nav'
            elif topic == '/cmd_vel_speed_limited':
                key = 'cmd_limit'
            elif topic == '/cmd_vel_raw':
                key = 'cmd_raw'
            elif topic == '/cmd_vel':
                key = 'cmd_final'
            elif topic == '/cmd_vel_controller':
                key = 'cmd_controller'
            else:
                key = 'cmd_teleop'
            self._sub(Twist, topic, self._twist_cb(key))

        self._sub(Twist, '/serial/robot_motion', self._twist_cb('motion'))
        self._sub(Odometry, '/odometry', self.on_odom)
        self._sub(Float64MultiArray, '/chassis_observation', self.on_obs)
        self._sub(JointState, '/serial/gimbal_joint_state', self.on_joint)
        self._sub(String, '/decision/state', self._str_cb('decision_state'))
        self._sub(String, '/decision/current_region', self._str_cb('decision_region'))
        self._sub(Bool, '/decision/autoaim_enable', self._bool_cb('autoaim_enable'))
        self._sub(Bool, '/autoaim/engaged', self._bool_cb('autoaim_engaged_cmd'))
        self._sub(Bool, '/decision/goal_blocked', self._bool_cb('decision_goal_blocked'))
        self._sub(Bool, '/goal_blocked', self._bool_cb('goal_blocked'))
        self._sub(Bool, '/inflation_escape_active', self._bool_cb('escape_active'))
        self._sub(ExampleUInt8, '/cmd_mode_request', self._u8_cb('cmd_mode'))
        self._sub(UInt8, '/spin_mode_request', self._u8_cb('spin_mode'))
        self._sub(Float32, '/recommended_recovery_distance',
                  lambda m: self.latest.__setitem__('recovery_dist', float(m.data)))
        self._sub(String, '/autoaim/status', self.on_autoaim_status)
        self._sub(NavPath, '/plan', self._path_cb('/plan', keep_for_metrics=True))
        self._sub(NavPath, '/plan_smoothed', self._path_cb('/plan_smoothed'))
        self._sub(NavPath, '/transformed_global_plan',
                  self._path_cb('/transformed_global_plan'))
        self._sub(PoseStamped, '/goal_pose', self.on_goal_pose)
        self._sub(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_action_status)

    def _str_cb(self, key):
        def cb(msg):
            self.latest[key] = msg.data
        return cb

    def _bool_cb(self, key):
        def cb(msg):
            self.latest[key] = bool(msg.data)
        return cb

    def _u8_cb(self, key):
        def cb(msg):
            self.latest[key] = int(msg.data)
        return cb

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.latest['odom_x'] = float(p.x)
        self.latest['odom_y'] = float(p.y)
        self.latest['odom_vx'] = float(msg.twist.twist.linear.x)
        self.latest['odom_vy'] = float(msg.twist.twist.linear.y)
        self.latest['odom_wz'] = float(msg.twist.twist.angular.z)

    def on_obs(self, msg):
        names = ('obs_chassis_yaw', 'obs_chassis_rate', 'obs_gimbal_yaw',
                 'obs_gimbal_rate', 'obs_joint_yaw', 'obs_joint_rate',
                 'obs_wheel_vx', 'obs_wheel_vy', 'obs_wheel_wz',
                 'obs_cmd_wz', 'obs_tracking', 'obs_age_ms')
        for i, name in enumerate(names):
            if i < len(msg.data):
                self.latest[name] = float(msg.data[i])

    def on_joint(self, msg):
        values = {}
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                values[name] = float(msg.position[i])
        if 'gimbal_yaw_joint' in values:
            self.latest['gimbal_yaw'] = values['gimbal_yaw_joint']
        if 'gimbal_pitch_joint' in values:
            self.latest['gimbal_pitch'] = values['gimbal_pitch_joint']
        if 'gimbal_yaw_odom_joint' in values:
            self.latest['gimbal_joint_yaw'] = values['gimbal_yaw_odom_joint']
        if 'gimbal_yaw_set_joint' in values:
            self.latest['gimbal_joint_yaw_set'] = values['gimbal_yaw_set_joint']

    def on_autoaim_status(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        self.latest['autoaim_enabled'] = bool(d.get('enabled', False))
        self.latest['autoaim_control'] = bool(d.get('control', False))
        self.latest['autoaim_search'] = bool(d.get('search_active', False))
        self.latest['autoaim_target'] = bool(d.get('target_present', False))
        self.latest['autoaim_engaged_status'] = bool(d.get('engaged', False))
        self.latest['autoaim_plan_yaw'] = float(d.get('plan_yaw', 0.0))
        self.latest['autoaim_plan_pitch'] = float(d.get('plan_pitch', 0.0))
        self.latest['autoaim_yaw_err_deg'] = float(d.get('yaw_error_deg', 0.0))
        self.latest['autoaim_pitch_err_deg'] = float(d.get('pitch_error_deg', 0.0))
        self.latest['autoaim_raw_detections'] = int(d.get('raw_detections', 0))
        self.autoaim_wall_t = float(d.get('wall_t', 0.0))

    def on_goal_pose(self, msg):
        p = msg.pose.position
        rec = {'t': stamp_of(self), 'frame_id': msg.header.frame_id,
               'x': float(p.x), 'y': float(p.y), 'z': float(p.z),
               'yaw': yaw_of_q(msg.pose.orientation)}
        self.goals_file.write(json.dumps(rec, separators=(',', ':')) + '\n')

    def on_action_status(self, msg):
        codes = [int(s.status) for s in msg.status_list]
        self.actions_file.write(json.dumps({
            't': stamp_of(self),
            'codes': codes,
        }, separators=(',', ':')) + '\n')

    def _pose_from_tf(self):
        try:
            tr = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time())
            p = tr.transform.translation
            return float(p.x), float(p.y), yaw_of_q(tr.transform.rotation)
        except Exception:
            return None

    def _path_metrics(self, x, y, yaw, now_ros):
        if self.path_points is None or len(self.path_points) < 2 or self.latest_path_t is None:
            return None, None, None, None
        pts = self.path_points
        best = (float('inf'), 0.0, 0.0, 0.0)
        total = 0.0
        seg_lens = []
        for i in range(len(pts) - 1):
            ax, ay = pts[i][0], pts[i][1]
            bx, by = pts[i + 1][0], pts[i + 1][1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            seg_len = math.sqrt(seg2)
            seg_lens.append(seg_len)
            total += seg_len
            if seg2 <= 1e-12:
                tproj = 0.0
            else:
                tproj = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg2))
            px, py = ax + tproj * dx, ay + tproj * dy
            dist = math.hypot(x - px, y - py)
            if dist < best[0]:
                along = sum(seg_lens[:-1]) + tproj * seg_len
                remaining = max(0.0, total - along)
                heading = math.atan2(dy, dx) if seg_len > 1e-9 else 0.0
                best = (dist, remaining, heading, tproj)
        crosstrack, remaining, tangent, _ = best
        heading_err = wrap(tangent - yaw) if tangent is not None else None
        age = max(0.0, now_ros - self.latest_path_t)
        return age, crosstrack, remaining, heading_err

    def write_row(self):
        now_mono = time.monotonic()
        now_ros = stamp_of(self)
        pose = self._pose_from_tf()
        row = {
            't_ros': now_ros,
            't_mono': now_mono,
            'pose_x': pose[0] if pose else None,
            'pose_y': pose[1] if pose else None,
            'pose_yaw': pose[2] if pose else None,
        }
        for key, value in self.latest.items():
            if key in FIELDS:
                row[key] = value
        if pose is not None:
            age, ct, rem, herr = self._path_metrics(pose[0], pose[1], pose[2], now_ros)
            if age is not None:
                row['path_age_s'] = age
                row['path_crosstrack_m'] = ct
                row['path_remaining_m'] = rem
                row['path_heading_err_deg'] = math.degrees(herr) if herr is not None else None
        try:
            self.csv_writer.writerow({k: fmt(row.get(k)) for k in FIELDS})
        except Exception as exc:
            self.get_logger().warn('csv write failed: %s' % exc)

    def close(self):
        for f in (self.csv_file, self.paths_file, self.goals_file, self.actions_file):
            try:
                f.flush()
                f.close()
            except Exception:
                pass


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--rate', type=float, default=50.0)
    args = ap.parse_args()
    rclpy.init()
    node = PatrolDataRecorder(args.out_dir, args.rate)
    stopping = False

    def on_signal(signum, frame):
        nonlocal stopping
        stopping = True
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.02)
    except Exception as exc:
        node.get_logger().warn('recorder stopped: %s' % exc)
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
