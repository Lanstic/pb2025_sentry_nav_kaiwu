#!/usr/bin/env python3
"""Finish the current sensor callback before tearing down its ROS context."""
import signal

import rclpy
from rclpy.signals import SignalHandlerOptions


def run_sensor(factory, args=None):
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        try:
            node = factory()
            try:
                while not stopping and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=.1)
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    from sentry_robot_comm.imu_frame_rotator import ImuFrameRotator

    run_sensor(ImuFrameRotator)
