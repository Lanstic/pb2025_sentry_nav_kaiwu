#!/usr/bin/env python3
"""Stationary wheel-encoder diagnostic for the lifted chassis.

Starts the serial driver, publishes zero /cmd_vel and a mode-2 spin request,
then records aggregate /serial/robot_motion plus optional per-wheel debug topics
published by firmware 0x01 diagnostic packets:
  /serial/debug/wh0_rpm ... wh3_rpm
  /serial/debug/wh0_cur ... wh3_cur
All processes are stopped and mode 0 is sent on exit.
"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from example_interfaces.msg import Float64
from example_interfaces.msg import UInt8 as DriverUInt8
from geometry_msgs.msg import Twist
from rclpy.node import Node


def stop_proc(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=4.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            pass


class WheelDiag(Node):
    def __init__(self):
        super().__init__('wheel_encoder_diag')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(
            DriverUInt8, '/cmd_mode_request', 10)
        self.motion_samples = []
        self.debug_samples = {
            f'wh{i}_{kind}': []
            for i in range(4)
            for kind in ('rpm', 'cur')
        }
        for extra in ('mode_req', 'beh_mode'):
            self.debug_samples[extra] = []
        self.create_subscription(
            Twist, '/serial/robot_motion', self.on_motion, 50)
        for name in self.debug_samples:
            self.create_subscription(
                Float64, f'/serial/debug/{name}',
                lambda msg, key=name: self.on_debug(key, msg), 50)

    def on_motion(self, msg):
        self.motion_samples.append({
            't': time.monotonic(),
            'vx': float(msg.linear.x),
            'vy': float(msg.linear.y),
            'wz': float(msg.angular.z),
        })

    def on_debug(self, key, msg):
        self.debug_samples[key].append({
            't': time.monotonic(),
            'value': float(msg.data),
        })


def stats(values):
    if not values:
        return None
    return {
        'count': len(values),
        'mean': sum(values) / len(values),
        'min': min(values),
        'max': max(values),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', default='/tmp/spin_live_test/wheel_diag.json')
    parser.add_argument('--params-file', default='')
    parser.add_argument('--mode', type=int, default=2)
    parser.add_argument('--spin-s', type=float, default=4.5)
    args = parser.parse_args()

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    driver_log_path = out_path.parent / 'wheel_diag_driver.log'
    driver_log = open(driver_log_path, 'w', encoding='utf-8')

    driver = None
    node = None
    rclpy.init()
    try:
        cmd = [
            'ros2', 'launch', 'standard_robot_pp_ros2',
            'standard_robot_pp_ros2.launch.py',
            'use_gimbal_manager:=False',
            'use_robot_description:=False',
            'use_respawn:=False',
        ]
        if args.params_file:
            cmd.append(f'params_file:={args.params_file}')
        driver = subprocess.Popen(
            cmd, stdout=driver_log, stderr=subprocess.STDOUT,
            start_new_session=True)
        time.sleep(1.0)
        node = WheelDiag()

        zero_period = 0.04
        mode_period = 0.10
        next_zero = time.monotonic()
        next_mode = time.monotonic()

        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_zero:
                node.cmd_pub.publish(Twist())
                next_zero += zero_period
            if now >= next_mode:
                msg = DriverUInt8()
                msg.data = int(args.mode)
                node.mode_pub.publish(msg)
                next_mode += mode_period
            rclpy.spin_once(node, timeout_sec=0.005)
            if node.motion_samples:
                break
        else:
            raise RuntimeError(
                'no /serial/robot_motion telemetry; '
                f'driver_log={driver_log_path}')

        # Capture the middle/late part of the spin after soft-start settles.
        start = time.monotonic()
        end = start + args.spin_s
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_zero:
                node.cmd_pub.publish(Twist())
                next_zero += zero_period
            if now >= next_mode:
                msg = DriverUInt8()
                msg.data = int(args.mode)
                node.mode_pub.publish(msg)
                next_mode += mode_period
            rclpy.spin_once(node, timeout_sec=0.005)

        summary_start = end - 1.5
        motion_rows = [
            row for row in node.motion_samples
            if summary_start <= row['t'] <= end
        ]
        summary = {
            'mode': args.mode,
            'spin_s': args.spin_s,
            'motion_samples': len(motion_rows),
            'motion': {
                'vx': stats([r['vx'] for r in motion_rows]),
                'vy': stats([r['vy'] for r in motion_rows]),
                'wz': stats([r['wz'] for r in motion_rows]),
            },
            'wheel_debug': {},
        }
        for name, samples in node.debug_samples.items():
            rows = [s['value'] for s in samples
                    if summary_start <= s['t'] <= end]
            summary['wheel_debug'][name] = stats(rows)
        out_path.write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8')
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    finally:
        if node is not None:
            try:
                stop = DriverUInt8()
                stop.data = 0
                for _ in range(5):
                    node.cmd_pub.publish(Twist())
                    node.mode_pub.publish(stop)
                    rclpy.spin_once(node, timeout_sec=0.02)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop_proc(driver)
        driver_log.close()


if __name__ == '__main__':
    main()
