#!/usr/bin/env python3
"""Read-only chassis observation from lower-computer serial telemetry.

The chassis board has no separate IMU.  The gimbal-side IMU gives the gimbal
world yaw and the GM6020 yaw motor encoder gives the gimbal-to-chassis joint
angle, so the chassis heading is:

    chassis_yaw = wrap(gimbal_yaw - gimbal_yaw_odom_joint)

This node derives the chassis yaw and filtered yaw rate from the existing
``/serial/gimbal_joint_state`` topic, combines them with the MCU wheel-derived
``/serial/robot_motion`` and the relay command ``/cmd_vel``, and publishes a
labelled ``Float64MultiArray`` for plotting/echoing.  It never publishes motion
commands.  An optional CSV file records the same samples.
"""

import argparse
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from example_interfaces.msg import UInt8
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, MultiArrayDimension


FIELDS = (
    'chassis_yaw',
    'chassis_yaw_rate',
    'gimbal_yaw',
    'gimbal_yaw_rate',
    'joint_yaw',
    'joint_yaw_rate',
    'wheel_vx',
    'wheel_vy',
    'wheel_wz',
    'cmd_wz',
    'tracking_request',
    'age_ms',
)


def wrap(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class ChassisEstimator:
    """Pure angular-rate estimator driven by gimbal yaw and GM6020 joint yaw."""

    def __init__(self, alpha=0.2, max_dt=0.2, rate_limit=20.0):
        self.alpha = max(0.0, min(1.0, float(alpha)))
        self.max_dt = float(max_dt)
        self.rate_limit = float(rate_limit)
        self.chassis_yaw = None
        self.chassis_yaw_rate = 0.0
        self.gimbal_yaw = None
        self.gimbal_yaw_rate = 0.0
        self.joint_yaw = None
        self.joint_yaw_rate = 0.0
        self.wheel_vx = None
        self.wheel_vy = None
        self.wheel_wz = None
        self.cmd_wz = None
        self.tracking_request = None
        self.last_joint_t = None
        self._last_gimbal_yaw = None
        self._last_joint_yaw = None
        self._last_chassis_yaw = None

    def _filter_rate(self, previous, delta_angle, dt):
        raw = wrap(delta_angle) / dt
        raw = max(-self.rate_limit, min(self.rate_limit, raw))
        return previous + self.alpha * (raw - previous)

    def update_joint(self, t, gimbal_yaw, joint_yaw):
        """Feed one (gimbal IMU yaw, GM6020 relative yaw) sample."""
        if not (math.isfinite(t) and math.isfinite(gimbal_yaw) and math.isfinite(joint_yaw)):
            return
        gimbal_yaw = wrap(gimbal_yaw)
        joint_yaw = wrap(joint_yaw)
        chassis_yaw = wrap(gimbal_yaw - joint_yaw)
        if self._last_chassis_yaw is not None and self._last_joint_yaw is not None:
            dt = t - self.last_joint_t
            if 1e-3 <= dt <= self.max_dt:
                self.chassis_yaw_rate = self._filter_rate(
                    self.chassis_yaw_rate, chassis_yaw - self._last_chassis_yaw, dt)
                self.gimbal_yaw_rate = self._filter_rate(
                    self.gimbal_yaw_rate, gimbal_yaw - self._last_gimbal_yaw, dt)
                self.joint_yaw_rate = self._filter_rate(
                    self.joint_yaw_rate, joint_yaw - self._last_joint_yaw, dt)
            else:
                # A gap or duplicate must not create a derivative spike.
                self.chassis_yaw_rate = 0.0
                self.gimbal_yaw_rate = 0.0
                self.joint_yaw_rate = 0.0
        self.chassis_yaw = chassis_yaw
        self.gimbal_yaw = gimbal_yaw
        self.joint_yaw = joint_yaw
        self._last_chassis_yaw = chassis_yaw
        self._last_gimbal_yaw = gimbal_yaw
        self._last_joint_yaw = joint_yaw
        self.last_joint_t = t

    def update_motion(self, vx, vy, wz):
        if all(math.isfinite(value) for value in (vx, vy, wz)):
            self.wheel_vx = float(vx)
            self.wheel_vy = float(vy)
            self.wheel_wz = float(wz)

    def update_cmd(self, wz):
        if math.isfinite(wz):
            self.cmd_wz = float(wz)

    def update_tracking(self, value):
        self.tracking_request = int(value)

    def snapshot(self, now):
        age_ms = (None if self.last_joint_t is None
                  else max(0.0, (float(now) - self.last_joint_t) * 1000.0))
        return {
            'chassis_yaw': self.chassis_yaw,
            'chassis_yaw_rate': self.chassis_yaw_rate if self.last_joint_t is not None else None,
            'gimbal_yaw': self.gimbal_yaw,
            'gimbal_yaw_rate': self.gimbal_yaw_rate if self.last_joint_t is not None else None,
            'joint_yaw': self.joint_yaw,
            'joint_yaw_rate': self.joint_yaw_rate if self.last_joint_t is not None else None,
            'wheel_vx': self.wheel_vx,
            'wheel_vy': self.wheel_vy,
            'wheel_wz': self.wheel_wz,
            'cmd_wz': self.cmd_wz,
            'tracking_request': self.tracking_request,
            'age_ms': age_ms,
        }


def snapshot_array(snapshot):
    """Return ordered float values for the Float64MultiArray data field."""
    values = []
    for name in FIELDS:
        value = snapshot.get(name)
        values.append(float('nan') if value is None or not math.isfinite(float(value))
                      else float(value))
    return values


class ChassisObserver(Node):
    def __init__(self, args):
        super().__init__('chassis_observer')
        self.estimator = ChassisEstimator(alpha=args.filter_alpha)
        self.args = args
        self.publisher = self.create_publisher(Float64MultiArray, args.output_topic, 10)
        self._joint_idx = None
        self.create_subscription(JointState, args.joint_topic, self.on_joint, 50)
        self.create_subscription(Twist, args.motion_topic, self.on_motion, 50)
        self.create_subscription(Twist, args.cmd_vel_topic, self.on_cmd, 20)
        self.create_subscription(UInt8, args.mode_topic, self.on_mode, 10)
        self.csv_file = None
        if args.csv:
            self.csv_file = open(args.csv, 'w', encoding='utf-8')
            self.csv_file.write('stamp,' + ','.join(FIELDS) + '\n')
            self.csv_file.flush()
        self.create_timer(1.0 / args.publish_rate, self.on_publish)
        if args.log_rate > 0.0:
            self.create_timer(1.0 / args.log_rate, self.on_log)
        self.get_logger().info(
            'chassis_observer started: joint=%s motion=%s cmd=%s mode=%s -> %s' % (
                args.joint_topic, args.motion_topic, args.cmd_vel_topic,
                args.mode_topic, args.output_topic))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joint(self, msg):
        idx = self._joint_idx
        if idx is None:
            try:
                idx = (msg.name.index('gimbal_yaw_joint'),
                       msg.name.index('gimbal_yaw_odom_joint'))
            except (AttributeError, ValueError):
                return
            self._joint_idx = idx
        try:
            gimbal_yaw = float(msg.position[idx[0]])
            joint_yaw = float(msg.position[idx[1]])
        except (IndexError, TypeError, ValueError):
            self._joint_idx = None
            return
        self.estimator.update_joint(self.now(), gimbal_yaw, joint_yaw)

    def on_motion(self, msg):
        self.estimator.update_motion(msg.linear.x, msg.linear.y, msg.angular.z)

    def on_cmd(self, msg):
        self.estimator.update_cmd(msg.angular.z)

    def on_mode(self, msg):
        self.estimator.update_tracking(msg.data)

    def on_publish(self):
        now = self.now()
        snapshot = self.estimator.snapshot(now)
        msg = Float64MultiArray()
        msg.layout.data_offset = 0
        msg.layout.dim = [
            MultiArrayDimension(label=','.join(FIELDS), size=len(FIELDS), stride=1)
        ]
        msg.data = snapshot_array(snapshot)
        self.publisher.publish(msg)
        if self.csv_file is not None:
            self.csv_file.write(
                '%.6f,' % now + ','.join(
                    'nan' if math.isnan(value) else '%.6f' % value
                    for value in msg.data) + '\n')
            self.csv_file.flush()

    def on_log(self):
        snapshot = self.estimator.snapshot(self.now())

        def value(name, scale=1.0, fmt='%+.2f'):
            item = snapshot.get(name)
            return 'nan' if item is None else fmt % (item * scale)

        self.get_logger().info(
            'chassis=%sdeg rate=%srad/s | gimbal=%sdeg %s | joint=%sdeg %s | '
            'wheel_wz=%s cmd_wz=%s tracking=%s age=%sms' % (
                value('chassis_yaw', 180.0 / math.pi, '%+.1f'),
                value('chassis_yaw_rate'),
                value('gimbal_yaw', 180.0 / math.pi, '%+.1f'),
                value('gimbal_yaw_rate'),
                value('joint_yaw', 180.0 / math.pi, '%+.1f'),
                value('joint_yaw_rate'),
                value('wheel_wz'),
                value('cmd_wz'),
                snapshot.get('tracking_request'),
                value('age_ms', 1.0, '%.0f')))

    def close(self):
        if self.csv_file is not None:
            self.csv_file.close()
            self.csv_file = None


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--joint-topic', default='/serial/gimbal_joint_state')
    parser.add_argument('--motion-topic', default='/serial/robot_motion')
    parser.add_argument('--cmd-vel-topic', default='/cmd_vel')
    parser.add_argument('--mode-topic', default='/cmd_mode_request')
    parser.add_argument('--output-topic', default='/chassis_observation')
    parser.add_argument('--filter-alpha', type=float, default=0.2,
                        help='derivative low-pass alpha per joint sample')
    parser.add_argument('--publish-rate', type=float, default=5.0)
    parser.add_argument('--log-rate', type=float, default=1.0)
    parser.add_argument('--csv', default=None, help='optional CSV output path')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='seconds to run; 0 runs until Ctrl-C')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    rclpy.init()
    node = ChassisObserver(args)
    start = time.monotonic()
    try:
        if args.duration > 0.0:
            while rclpy.ok() and time.monotonic() - start < args.duration:
                rclpy.spin_once(node, timeout_sec=0.05)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
