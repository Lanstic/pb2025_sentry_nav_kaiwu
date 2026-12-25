#!/usr/bin/env python3
"""Stationary real-robot test of the 3 <-> 8 rad/s small-spin speed step.

Starts the serial driver, chassis observer and nav_spin_request, continuously
publishes zero /cmd_vel (no translation), then drives /spin_mode_request:
  mode 2 (3 rad/s) -> mode 4 (8 rad/s) -> stop refreshing (timeout fallback 2).

Safety: requires the baseline spin to be near 3 rad/s before requesting mode 4;
on any failure it requests mode 0 and zero translation, then stops children.
Run on the Jetson in a clear area with remote/e-stop ready.
"""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, UInt8
from example_interfaces.msg import UInt8 as DriverUInt8


CHASSIS_OBS_INDEX = {
    'chassis_yaw': 0,
    'chassis_yaw_rate': 1,
    'gimbal_yaw': 2,
    'gimbal_yaw_rate': 3,
    'joint_yaw': 4,
    'joint_yaw_rate': 5,
    'wheel_vx': 6,
    'wheel_vy': 7,
    'wheel_wz': 8,
    'cmd_wz': 9,
    'tracking_request': 10,
    'age_ms': 11,
}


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
        proc.wait(timeout=2.0)


def unwrap(values):
    if not values:
        return []
    out = [values[0]]
    for value in values[1:]:
        delta = value - out[-1]
        while delta > math.pi:
            delta -= 2.0 * math.pi
        while delta < -math.pi:
            delta += 2.0 * math.pi
        out.append(out[-1] + delta)
    return out


class LiveSpinTest(Node):
    def __init__(self):
        super().__init__('live_spin_step_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(UInt8, '/spin_mode_request', 10)
        self.obs_samples = []
        self.cmd_mode_samples = []
        self.obs_sub = self.create_subscription(
            Float64MultiArray, '/chassis_observation', self.on_obs, 50)
        self.cmd_mode_sub = self.create_subscription(
            DriverUInt8, '/cmd_mode_request', self.on_cmd_mode, 50)

    def on_obs(self, msg):
        data = [float(v) for v in msg.data]
        sample = {'t': time.monotonic()}
        for name, idx in CHASSIS_OBS_INDEX.items():
            sample[name] = data[idx] if idx < len(data) else float('nan')
        self.obs_samples.append(sample)

    def on_cmd_mode(self, msg):
        self.cmd_mode_samples.append(
            {'t': time.monotonic(), 'mode': int(msg.data)})

    def publish_zero_cmd(self):
        self.cmd_pub.publish(Twist())

    def publish_spin_mode(self, mode):
        msg = UInt8()
        msg.data = int(mode)
        self.mode_pub.publish(msg)


def phase_samples(samples, start, end):
    return [s for s in samples if start <= s['t'] <= end]


def valid(sample):
    rate = sample.get('chassis_yaw_rate')
    age = sample.get('age_ms')
    return (rate is not None and math.isfinite(rate) and
            age is not None and math.isfinite(age) and age < 500.0)


def summary_for(samples, start, end):
    rows = phase_samples(samples, start, end)
    rates = [s['chassis_yaw_rate'] for s in rows if valid(s)]
    gyaw = [s['gimbal_yaw'] for s in rows if math.isfinite(s.get('gimbal_yaw', float('nan')))]
    vx = [s['wheel_vx'] for s in rows if math.isfinite(s.get('wheel_vx', float('nan')))]
    vy = [s['wheel_vy'] for s in rows if math.isfinite(s.get('wheel_vy', float('nan')))]
    ages = [s['age_ms'] for s in rows if math.isfinite(s.get('age_ms', float('nan')))]
    if not rates:
        return {'samples': 0}
    unwrapped = unwrap(gyaw)
    drift = (max(unwrapped) - min(unwrapped)) if unwrapped else float('nan')
    return {
        'samples': len(rates),
        'rate_mean': sum(rates) / len(rates),
        'rate_min': min(rates),
        'rate_max': max(rates),
        'gimbal_yaw_drift_rad': drift,
        'gimbal_yaw_drift_deg': math.degrees(drift) if math.isfinite(drift) else float('nan'),
        'wheel_vx_max_abs': max(abs(v) for v in vx) if vx else float('nan'),
        'wheel_vy_max_abs': max(abs(v) for v in vy) if vy else float('nan'),
        'age_ms_max': max(ages) if ages else float('nan'),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spin-script', required=True)
    parser.add_argument('--observer-script', required=True)
    parser.add_argument('--out', default='/tmp/spin_live_test/summary.json')
    parser.add_argument('--baseline-s', type=float, default=4.0)
    parser.add_argument('--high-hold-s', type=float, default=5.0)
    parser.add_argument('--decel-s', type=float, default=4.0)
    parser.add_argument('--base-rate', type=float, default=3.0)
    parser.add_argument('--high-rate', type=float, default=8.0)
    args = parser.parse_args()

    out_dir = Path(args.out).parent
    out_dir.mkdir(parents=True, exist_ok=True)
    driver_log = open(out_dir / 'driver.log', 'w', encoding='utf-8')
    spin_log = open(out_dir / 'nav_spin_request.log', 'w', encoding='utf-8')
    observer_log = open(out_dir / 'observer.log', 'w', encoding='utf-8')

    driver = spin = observer = None
    node = None
    rclpy.init()
    try:
        driver = subprocess.Popen(
            ['ros2', 'launch', 'standard_robot_pp_ros2',
             'standard_robot_pp_ros2.launch.py',
             'use_gimbal_manager:=False', 'use_robot_description:=False',
             'use_respawn:=False'],
            stdout=driver_log, stderr=subprocess.STDOUT,
            start_new_session=True)
        time.sleep(1.0)
        spin = subprocess.Popen(
            [sys.executable, args.spin_script,
             '--mode', '2', '--rate-hz', '10.0', '--release-sec', '0.6',
             '--mode-topic', '/spin_mode_request', '--override-timeout', '1.0'],
            stdout=spin_log, stderr=subprocess.STDOUT,
            start_new_session=True)
        observer = subprocess.Popen(
            [sys.executable, args.observer_script,
             '--publish-rate', '20.0', '--log-rate', '0.0'],
            stdout=observer_log, stderr=subprocess.STDOUT,
            start_new_session=True)

        node = LiveSpinTest()
        zero_period = 0.04
        mode_period = 0.10
        next_zero = time.monotonic()
        next_mode = time.monotonic()

        # Wait until observer has fresh valid telemetry from serial.
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_zero:
                node.publish_zero_cmd()
                next_zero += zero_period
            if now >= next_mode:
                node.publish_spin_mode(2)
                next_mode += mode_period
            rclpy.spin_once(node, timeout_sec=0.005)
            if any(valid(s) for s in node.obs_samples[-10:]):
                break
        else:
            raise RuntimeError(
                'no valid /chassis_observation telemetry; is the serial driver online? '
                f'driver_log={out_dir / "driver.log"}')

        # Baseline phase: mode 2 (3 rad/s).
        base_start = time.monotonic()
        base_end = base_start + args.baseline_s
        while time.monotonic() < base_end:
            now = time.monotonic()
            if now >= next_zero:
                node.publish_zero_cmd()
                next_zero += zero_period
            if now >= next_mode:
                node.publish_spin_mode(2)
                next_mode += mode_period
            rclpy.spin_once(node, timeout_sec=0.005)

        baseline = summary_for(node.obs_samples, base_end - 1.5, base_end)
        if baseline.get('samples', 0) < 5:
            raise RuntimeError(f'baseline telemetry too sparse: {baseline}')
        base_mean = baseline['rate_mean']
        if abs(abs(base_mean) - args.base_rate) > 1.0:
            raise RuntimeError(
                'baseline spin is not near 3 rad/s; refusing to request 8 rad/s. '
                f'baseline={baseline}')

        # High phase: mode 4 (8 rad/s) for high_hold_s.
        high_start = time.monotonic()
        high_end = high_start + args.high_hold_s
        while time.monotonic() < high_end:
            now = time.monotonic()
            if now >= next_zero:
                node.publish_zero_cmd()
                next_zero += zero_period
            if now >= next_mode:
                node.publish_spin_mode(4)
                next_mode += mode_period
            rclpy.spin_once(node, timeout_sec=0.005)

        high_hold = summary_for(node.obs_samples, high_start, high_end)
        high_tail = summary_for(node.obs_samples, high_end - 1.5, high_end)

        # Stop refreshing /spin_mode_request: nav_spin_request falls back to 2 after 1 s.
        fallback_start = time.monotonic()
        decel_end = fallback_start + args.decel_s
        while time.monotonic() < decel_end:
            now = time.monotonic()
            if now >= next_zero:
                node.publish_zero_cmd()
                next_zero += zero_period
            rclpy.spin_once(node, timeout_sec=0.005)

        deccel_tail = summary_for(node.obs_samples, decel_end - 1.2, decel_end)

        # Timing metrics.
        peak_rate = max((abs(s['chassis_yaw_rate']) for s in phase_samples(
            node.obs_samples, high_start, high_end) if valid(s)), default=float('nan'))
        high_cross = next((s['t'] - high_start for s in phase_samples(
            node.obs_samples, high_start, high_end)
            if valid(s) and abs(s['chassis_yaw_rate']) >= 7.8), None)
        fallback_transition = next((
            m['t'] - fallback_start for m in node.cmd_mode_samples
            if m['t'] >= fallback_start and m['mode'] == 2), None)
        low_cross = next((s['t'] - fallback_start for s in phase_samples(
            node.obs_samples, fallback_start, decel_end)
            if valid(s) and abs(s['chassis_yaw_rate']) <= 3.4), None)

        passed = (
            baseline['samples'] >= 5 and
            abs(abs(baseline['rate_mean']) - args.base_rate) <= 0.8 and
            peak_rate >= 7.5 and
            abs(abs(high_tail.get('rate_mean', 0.0)) - args.high_rate) <= 0.6 and
            deccel_tail.get('samples', 0) >= 3 and
            abs(abs(deccel_tail.get('rate_mean', 0.0)) - args.base_rate) <= 0.5
        )
        summary = {
            'pass': bool(passed),
            'baseline': baseline,
            'high_peak_rate': peak_rate,
            'high_cross_7p8_s': high_cross,
            'high_hold': high_hold,
            'high_tail': high_tail,
            'fallback_cmd_mode_2_delay_s': fallback_transition,
            'decel_cross_3p4_s': low_cross,
            'decel_tail': deccel_tail,
            'obs_sample_count': len(node.obs_samples),
            'cmd_mode_events': node.cmd_mode_samples,
        }
        Path(args.out).write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2), flush=True)
        return 0 if passed else 1
    except Exception as exc:
        print(f'ERROR: {exc}', file=sys.stderr, flush=True)
        try:
            if node is not None:
                end = time.monotonic() + 0.5
                while time.monotonic() < end:
                    node.publish_zero_cmd()
                    node.publish_spin_mode(0)
                    rclpy.spin_once(node, timeout_sec=0.01)
                    time.sleep(0.02)
        except Exception:
            pass
        return 1
    finally:
        try:
            if node is not None:
                end = time.monotonic() + 0.4
                while time.monotonic() < end:
                    node.publish_zero_cmd()
                    node.publish_spin_mode(0)
                    rclpy.spin_once(node, timeout_sec=0.01)
                    time.sleep(0.02)
        except Exception:
            pass
        stop_proc(observer)
        stop_proc(spin)
        stop_proc(driver)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for f in (driver_log, spin_log, observer_log):
            f.close()


if __name__ == '__main__':
    sys.exit(main())
