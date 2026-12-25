#!/usr/bin/env python3
"""3 -> 8 -> 3 rad/s stationary spin test with per-wheel encoder telemetry.

Starts serial driver (debug:=true params), chassis observer and
nav_spin_request, publishes zero /cmd_vel and drives /spin_mode_request:
  baseline mode 2 -> high mode 4 -> stop refresh (timeout fallback 2).
Works on the ground (verifies IMU yaw rate) or lifted (verifies per-wheel
encoder RPM/current and chassis mode). All motion is zero translation; mode 0
is requested and all children are stopped on exit.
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
from example_interfaces.msg import Float64
from example_interfaces.msg import UInt8 as DriverUInt8
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, UInt8


OBS_INDEX = {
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

DEBUG_KEYS = (
    [f'wh{i}_rpm' for i in range(4)] +
    [f'wh{i}_cur' for i in range(4)] +
    ['mode_req', 'beh_mode']
)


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


class SpinSequenceTest(Node):
    def __init__(self):
        super().__init__('spin_wheel_sequence_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(UInt8, '/spin_mode_request', 10)
        self.obs_samples = []
        self.cmd_mode_samples = []
        self.debug_samples = {key: [] for key in DEBUG_KEYS}
        self.create_subscription(
            Float64MultiArray, '/chassis_observation', self.on_obs, 50)
        self.create_subscription(
            DriverUInt8, '/cmd_mode_request', self.on_cmd_mode, 50)
        for name in DEBUG_KEYS:
            self.create_subscription(
                Float64, f'/serial/debug/{name}',
                lambda msg, key=name: self.on_debug(key, msg), 50)

    def on_obs(self, msg):
        data = [float(v) for v in msg.data]
        sample = {'t': time.monotonic()}
        for name, idx in OBS_INDEX.items():
            sample[name] = data[idx] if idx < len(data) else float('nan')
        self.obs_samples.append(sample)

    def on_cmd_mode(self, msg):
        self.cmd_mode_samples.append({'t': time.monotonic(), 'mode': int(msg.data)})

    def on_debug(self, key, msg):
        self.debug_samples[key].append({'t': time.monotonic(), 'value': float(msg.data)})

    def publish_zero_cmd(self):
        self.cmd_pub.publish(Twist())

    def publish_spin_mode(self, mode):
        msg = UInt8()
        msg.data = int(mode)
        self.mode_pub.publish(msg)


def samples_between(samples, start, end):
    return [s for s in samples if start <= s['t'] <= end]


def stats(values):
    if not values:
        return None
    return {
        'count': len(values),
        'mean': sum(values) / len(values),
        'min': min(values),
        'max': max(values),
    }


def debug_stats(node, start, end):
    out = {}
    for key in DEBUG_KEYS:
        out[key] = stats([
            s['value'] for s in samples_between(node.debug_samples[key], start, end)
        ])
    return out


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


def valid_obs(sample):
    rate = sample.get('chassis_yaw_rate')
    age = sample.get('age_ms')
    return (rate is not None and math.isfinite(rate) and
            age is not None and math.isfinite(age) and age < 500.0)


def phase_summary(node, start, end, tail_sec=1.5):
    rows = samples_between(node.obs_samples, start, end)
    tail = samples_between(node.obs_samples, max(start, end - tail_sec), end)
    rates = [s['chassis_yaw_rate'] for s in tail if valid_obs(s)]
    all_rates = [s['chassis_yaw_rate'] for s in rows if valid_obs(s)]
    gyaw = [s['gimbal_yaw'] for s in rows if math.isfinite(s.get('gimbal_yaw', float('nan')))]
    vx = [s['wheel_vx'] for s in rows if math.isfinite(s.get('wheel_vx', float('nan')))]
    vy = [s['wheel_vy'] for s in rows if math.isfinite(s.get('wheel_vy', float('nan')))]
    unwrapped = unwrap(gyaw)
    return {
        'obs_samples_tail': len(rates),
        'rate_mean_tail': sum(rates) / len(rates) if rates else float('nan'),
        'rate_min_tail': min(rates) if rates else float('nan'),
        'rate_max_tail': max(rates) if rates else float('nan'),
        'rate_peak_abs': max((abs(v) for v in all_rates), default=float('nan')),
        'gimbal_yaw_drift_deg': (math.degrees(max(unwrapped) - min(unwrapped))
                                 if unwrapped else float('nan')),
        'wheel_vx_max_abs': max((abs(v) for v in vx), default=float('nan')),
        'wheel_vy_max_abs': max((abs(v) for v in vy), default=float('nan')),
        'debug': debug_stats(node, start, end),
        '_debug_tail': debug_stats(node, max(start, end - tail_sec), end),
    }


def mean_wheel_rpm_abs(debug_tail):
    vals = []
    for i in range(4):
        s = debug_tail.get(f'wh{i}_rpm')
        if s and s['count'] > 0:
            vals.append(abs(s['mean']))
    return sum(vals) / len(vals) if len(vals) == 4 else float('nan')


def all_wheels_present(debug_tail):
    return all(
        debug_tail.get(f'wh{i}_rpm') and debug_tail[f'wh{i}_rpm']['count'] > 0
        for i in range(4)
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spin-script', required=True)
    parser.add_argument('--observer-script', required=True)
    parser.add_argument('--params-file', required=True)
    parser.add_argument('--out', default='/tmp/spin_live_test/spin_sequence.json')
    parser.add_argument('--baseline-s', type=float, default=4.0)
    parser.add_argument('--high-hold-s', type=float, default=5.0)
    parser.add_argument('--decel-s', type=float, default=4.0)
    parser.add_argument('--base-rate', type=float, default=3.0)
    parser.add_argument('--high-rate', type=float, default=8.0)
    args = parser.parse_args()

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    driver_log = open(out_path.parent / 'sequence_driver.log', 'w', encoding='utf-8')
    spin_log = open(out_path.parent / 'sequence_spin.log', 'w', encoding='utf-8')
    observer_log = open(out_path.parent / 'sequence_observer.log', 'w', encoding='utf-8')
    driver = spin = observer = None
    node = None
    rclpy.init()
    try:
        driver = subprocess.Popen(
            ['ros2', 'launch', 'standard_robot_pp_ros2',
             'standard_robot_pp_ros2.launch.py',
             'use_gimbal_manager:=False', 'use_robot_description:=False',
             'use_respawn:=False', f'params_file:={args.params_file}'],
            stdout=driver_log, stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(1.0)
        spin = subprocess.Popen(
            [sys.executable, args.spin_script, '--mode', '2',
             '--rate-hz', '10.0', '--release-sec', '0.6',
             '--mode-topic', '/spin_mode_request', '--override-timeout', '1.0'],
            stdout=spin_log, stderr=subprocess.STDOUT, start_new_session=True)
        observer = subprocess.Popen(
            [sys.executable, args.observer_script,
             '--publish-rate', '20.0', '--log-rate', '0.0'],
            stdout=observer_log, stderr=subprocess.STDOUT, start_new_session=True)

        node = SpinSequenceTest()
        zero_period = 0.04
        mode_period = 0.10
        next_zero = time.monotonic()
        next_mode = time.monotonic()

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
            debug_ready = all(len(node.debug_samples[f'wh{i}_rpm']) > 0 for i in range(4))
            obs_ready = any(valid_obs(s) for s in node.obs_samples[-10:])
            if obs_ready and debug_ready:
                break
        else:
            raise RuntimeError(
                'missing telemetry; driver debug/firmware diagnostic packet not active? '
                f'driver_log={out_path.parent / "sequence_driver.log"}')

        def spin_for(duration, mode=None):
            end = time.monotonic() + duration
            nonlocal next_zero, next_mode
            while time.monotonic() < end:
                now = time.monotonic()
                if now >= next_zero:
                    node.publish_zero_cmd()
                    next_zero += zero_period
                if mode is not None and now >= next_mode:
                    node.publish_spin_mode(mode)
                    next_mode += mode_period
                rclpy.spin_once(node, timeout_sec=0.005)
            return end

        base_start = time.monotonic()
        base_end = spin_for(args.baseline_s, 2)
        baseline = phase_summary(node, base_start, base_end)
        base_debug_tail = baseline['_debug_tail']
        base_rpm = mean_wheel_rpm_abs(base_debug_tail)
        lifts_mode = abs(abs(baseline['rate_mean_tail']) - args.base_rate) > 1.0
        if lifts_mode:
            if not all_wheels_present(base_debug_tail):
                raise RuntimeError(f'lifted baseline missing wheel debug: {baseline["debug"]}')
            if not (math.isfinite(base_rpm) and base_rpm > 200.0):
                raise RuntimeError(
                    f'not spinning in baseline and wheel RPM too low: '
                    f'base_rpm={base_rpm}, rate={baseline["rate_mean_tail"]}, '
                    f'debug={base_debug_tail}')

        high_start = time.monotonic()
        high_end = spin_for(args.high_hold_s, 4)
        high = phase_summary(node, high_start, high_end)
        high_rpm = mean_wheel_rpm_abs(high['_debug_tail'])

        fallback_start = time.monotonic()
        fallback_end = spin_for(args.decel_s)
        decel = phase_summary(node, fallback_start, fallback_end)
        decel_rpm = mean_wheel_rpm_abs(decel['_debug_tail'])

        for phase in (baseline, high, decel):
            phase['debug_tail'] = phase.pop('_debug_tail')

        mode_req_base = baseline['debug_tail']['mode_req']
        mode_req_high = high['debug_tail']['mode_req']
        mode_req_decel = decel['debug_tail']['mode_req']
        beh_base = baseline['debug_tail']['beh_mode']
        beh_high = high['debug_tail']['beh_mode']
        beh_decel = decel['debug_tail']['beh_mode']

        fallback_transition = next((
            m['t'] - fallback_start for m in node.cmd_mode_samples
            if m['t'] >= fallback_start and m['mode'] == 2), None)

        debug_ok = all(
            all_wheels_present(phase['debug_tail'])
            for phase in (baseline, high, decel)
        )
        mode_ok = (
            mode_req_base and mode_req_base['mean'] == 2.0 and
            mode_req_high and mode_req_high['mean'] == 4.0 and
            mode_req_decel and mode_req_decel['mean'] == 2.0 and
            beh_base and beh_base['mean'] == 7.0 and
            beh_high and beh_high['mean'] == 7.0 and
            beh_decel and beh_decel['mean'] == 7.0
        )

        if lifts_mode:
            rpm_up = (math.isfinite(base_rpm) and math.isfinite(high_rpm)
                      and high_rpm >= base_rpm * 1.35)
            rpm_down = (math.isfinite(high_rpm) and math.isfinite(decel_rpm)
                        and decel_rpm <= high_rpm * 0.80
                        and abs(decel_rpm - base_rpm) <= base_rpm * 0.60)
            passed = bool(debug_ok and mode_ok and rpm_up and rpm_down)
        else:
            peak_rate = high['rate_peak_abs']
            high_cross = next((
                s['t'] - high_start for s in samples_between(
                    node.obs_samples, high_start, high_end)
                if valid_obs(s) and abs(s['chassis_yaw_rate']) >= 7.8
            ), None)
            low_cross = next((
                s['t'] - fallback_start for s in samples_between(
                    node.obs_samples, fallback_start, fallback_end)
                if valid_obs(s) and abs(s['chassis_yaw_rate']) <= 3.4
            ), None)
            passed = bool(
                debug_ok and mode_ok and
                abs(abs(baseline['rate_mean_tail']) - args.base_rate) <= 0.8 and
                peak_rate >= 7.5 and
                abs(abs(high['rate_mean_tail']) - args.high_rate) <= 0.6 and
                decel['obs_samples_tail'] >= 3 and
                abs(abs(decel['rate_mean_tail']) - args.base_rate) <= 0.5
            )
            high['high_cross_7p8_s'] = high_cross
            decel['decel_cross_3p4_s'] = low_cross

        summary = {
            'pass': passed,
            'lifted_mode': bool(lifts_mode),
            'wheel_rpm_abs_mean': {
                'baseline': base_rpm,
                'high': high_rpm,
                'decel': decel_rpm,
            },
            'baseline': baseline,
            'high': high,
            'decel': decel,
            'fallback_cmd_mode_2_delay_s': fallback_transition,
            'debug_ok': debug_ok,
            'mode_ok': mode_ok,
        }
        out_path.write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2), flush=True)
        return 0 if passed else 1
    except Exception as exc:
        print(f'ERROR: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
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
