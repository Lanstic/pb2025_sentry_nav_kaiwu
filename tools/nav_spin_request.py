#!/usr/bin/env python3
"""Publish the firmware small-spin request (tracking==2) and release it on exit.

Run this node as a child of start_nav.sh so the serial driver receives a
continuous ``/cmd_mode_request`` value of 2.  On SIGINT/SIGTERM (including
``start_nav.sh stop``) it publishes 0 for a short period before exiting so the
firmware leaves CHASSIS_AUTO_SPIN on the next control frame.
"""

import argparse
import signal
import time

import rclpy
from example_interfaces.msg import UInt8
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class SpinRequestNode(Node):
    def __init__(self, mode=2, rate_hz=10.0, release_sec=0.6):
        super().__init__('nav_spin_request')
        self.mode = int(mode)
        self.rate_hz = max(1.0, float(rate_hz))
        self.release_sec = max(0.0, float(release_sec))
        if not 0 <= self.mode <= 255:
            raise ValueError('mode must be an integer in [0, 255]')
        self.publisher = self.create_publisher(UInt8, '/cmd_mode_request', 10)

    def publish(self, value):
        message = UInt8()
        message.data = int(value)
        self.publisher.publish(message)

    def spin_until_stopped(self, should_stop):
        period = 1.0 / self.rate_hz
        while not should_stop() and rclpy.ok():
            self.publish(self.mode)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(period)

    def release(self):
        """Best-effort mode 0 release; remains bounded even if already stopping."""
        period = 1.0 / self.rate_hz
        deadline = time.monotonic() + self.release_sec
        while time.monotonic() < deadline:
            self.publish(0)
            if rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(period)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', type=int, default=2)
    parser.add_argument('--rate-hz', type=float, default=10.0)
    parser.add_argument('--release-sec', type=float, default=0.6)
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
                               release_sec=command_args.release_sec)
        node.get_logger().info(
            'nav_spin_request started: mode=%d rate=%.1fHz release=%.2fs' % (
                node.mode, node.rate_hz, node.release_sec))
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
