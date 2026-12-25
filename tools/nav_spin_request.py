#!/usr/bin/env python3
"""Publish the firmware small-spin request and release it on exit.

Run this node as a child of start_nav.sh so the serial driver receives a
continuous ``/cmd_mode_request`` value.  On SIGINT/SIGTERM (including
``start_nav.sh stop``) it publishes 0 for a short period before exiting so the
firmware leaves CHASSIS_AUTO_SPIN on the next control frame.

Mode values:
  0 = no request
  2 = chassis auto spin at 3 rad/s (gimbal holds its world angle)
  4 = chassis auto spin at 8 rad/s (gimbal holds its world angle)

The optional ``/spin_mode_request`` topic lets the decision node temporarily
request mode 4.  If that override is not refreshed within
``--override-timeout`` seconds, the node falls back to ``--mode`` (default 2),
so losing the decision node never leaves the robot in high-speed spin.
"""

import argparse
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from example_interfaces.msg import UInt8 as DriverUInt8
from std_msgs.msg import UInt8 as StdUInt8


ALLOWED_MODES = (0, 2, 4)


class SpinRequestNode(Node):
    def __init__(self, mode=2, rate_hz=10.0, release_sec=0.6,
                 mode_topic='/spin_mode_request', override_timeout=1.0):
        super().__init__('nav_spin_request')
        self.default_mode = int(mode)
        if self.default_mode not in ALLOWED_MODES:
            raise ValueError('mode must be one of 0, 2, 4')
        self.mode = self.default_mode
        self.rate_hz = max(1.0, float(rate_hz))
        self.release_sec = max(0.0, float(release_sec))
        self.override_timeout = max(0.0, float(override_timeout))
        self.last_override = None
        self.publisher = self.create_publisher(DriverUInt8, '/cmd_mode_request', 10)
        self.mode_subscription = None
        if mode_topic:
            self.mode_subscription = self.create_subscription(
                StdUInt8, mode_topic, self.on_mode_request, 10)

    def publish(self, value):
        message = DriverUInt8()
        message.data = int(value)
        self.publisher.publish(message)

    def on_mode_request(self, msg):
        if msg.data not in ALLOWED_MODES:
            self.get_logger().warn(
                f'ignoring invalid spin mode request {msg.data}')
            return
        if int(msg.data) != self.mode:
            self.get_logger().info(
                f'spin mode override -> {int(msg.data)}')
        self.mode = int(msg.data)
        self.last_override = time.monotonic()

    def current_mode(self):
        if (self.override_timeout > 0.0 and self.last_override is not None
                and time.monotonic() - self.last_override > self.override_timeout):
            if self.mode != self.default_mode:
                self.get_logger().warn(
                    f'spin mode override stale, fallback to {self.default_mode}')
            self.mode = self.default_mode
            self.last_override = None
        return self.mode

    def spin_until_stopped(self, should_stop):
        period = 1.0 / self.rate_hz
        while not should_stop() and rclpy.ok():
            self.publish(self.current_mode())
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(period)

    def release(self):
        """Best-effort mode 0 release; remains bounded even if already stopping."""
        period = 1.0 / self.rate_hz
        deadline = time.monotonic() + self.release_sec
        while time.monotonic() < deadline:
            self.publish(0)
            if rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(period)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', type=int, default=2)
    parser.add_argument('--rate-hz', type=float, default=10.0)
    parser.add_argument('--release-sec', type=float, default=0.6)
    parser.add_argument('--mode-topic', default='/spin_mode_request')
    parser.add_argument('--override-timeout', type=float, default=1.0)
    return parser.parse_args(argv)


def main(argv=None):
    command_args = parse_args(argv)
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, request_stop)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = SpinRequestNode(mode=command_args.mode,
                               rate_hz=command_args.rate_hz,
                               release_sec=command_args.release_sec,
                               mode_topic=command_args.mode_topic,
                               override_timeout=command_args.override_timeout)
        node.get_logger().info(
            'nav_spin_request started: mode=%d rate=%.1fHz release=%.2fs '
            'mode_topic=%s timeout=%.2fs' % (
                node.default_mode, node.rate_hz, node.release_sec,
                command_args.mode_topic, node.override_timeout))
        node.spin_until_stopped(lambda: stopping)
        node.release()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    main()
