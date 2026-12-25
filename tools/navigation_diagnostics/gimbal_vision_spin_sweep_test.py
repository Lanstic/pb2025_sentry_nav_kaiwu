#!/usr/bin/env python3
"""Stationary real-robot diagnostic: gimbal tracking error vs spin speed.

Builds on gimbal_vision_spin_test.py.  Publishes zero /cmd_vel, drives
/cmd_mode_request 2 -> 4 -> 0, and publishes a fixed /cmd_gimbal_joint target
continuously while the chassis ramps 3 -> 8 rad/s so the steady angle error at
each spin rate can be measured.  Then steps the same target both directions at
8 rad/s to check whether the residual error has a fixed bias along the spin
direction.  Never publishes /cmd_shoot.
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
from example_interfaces.msg import UInt8 as ModeUInt8
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


OBS_INDEX = {
    'chassis_yaw': 0, 'chassis_yaw_rate': 1,
    'gimbal_yaw': 2, 'gimbal_yaw_rate': 3,
    'joint_yaw': 4, 'joint_yaw_rate': 5,
    'wheel_vx': 6, 'wheel_vy': 7, 'wheel_wz': 8,
    'cmd_wz': 9, 'tracking_request': 10, 'age_ms': 11,
}


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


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


class TestNode(Node):
    def __init__(self):
        super().__init__('gimbal_vision_spin_sweep_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(ModeUInt8, '/cmd_mode_request', 10)
        self.gimbal_pub = self.create_publisher(JointState, '/cmd_gimbal_joint', 10)
        self.obs_samples = []
        self.joint_samples = []
        self.gimbal_cmd_samples = []
        self.latest_pitch = None
        self.create_subscription(Float64MultiArray, '/chassis_observation', self.on_obs, 50)
        self.create_subscription(JointState, '/serial/gimbal_joint_state', self.on_joint, 50)

    def on_obs(self, msg):
        row = {'t': time.monotonic()}
        for name, idx in OBS_INDEX.items():
            row[name] = float(msg.data[idx]) if idx < len(msg.data) else float('nan')
        self.obs_samples.append(row)

    def on_joint(self, msg):
        values = {}
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                values[name] = float(msg.position[i])
        pitch = values.get('gimbal_pitch_joint')
        if pitch is not None and math.isfinite(pitch):
            self.latest_pitch = pitch
        self.joint_samples.append({
            't': time.monotonic(),
            'yaw': values.get('gimbal_yaw_joint'),
            'pitch': pitch,
            'joint_yaw': values.get('gimbal_yaw_odom_joint'),
        })

    def zero_cmd(self):
        self.cmd_pub.publish(Twist())

    def mode(self, value):
        msg = ModeUInt8()
        msg.data = int(value)
        self.mode_pub.publish(msg)

    def gimbal(self, yaw, pitch):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['gimbal_pitch_joint', 'gimbal_yaw_joint']
        msg.position = [float(pitch), float(yaw)]
        self.gimbal_pub.publish(msg)
        self.gimbal_cmd_samples.append({
            't': time.monotonic(), 'yaw': float(yaw), 'pitch': float(pitch)})


def stats(values):
    if not values:
        return None
    s = sorted(values)
    return {'n': len(s), 'mean': sum(s) / len(s), 'min': s[0], 'max': s[-1],
            'p95': s[min(len(s) - 1, int(0.95 * (len(s) - 1)))]}


def phase_summary(node, start, end, target_yaw=None, target_pitch=None):
    rows = [r for r in node.obs_samples if start <= r['t'] <= end]
    jrows = [r for r in node.joint_samples if start <= r['t'] <= end and r.get('yaw') is not None]
    if not rows:
        return {'samples': 0}
    gyaw = [r['gimbal_yaw'] for r in rows if math.isfinite(r.get('gimbal_yaw', float('nan')))]
    rates = [r['chassis_yaw_rate'] for r in rows if math.isfinite(r.get('chassis_yaw_rate', float('nan')))]

    def unwrap_span(values):
        if not values:
            return 0.0
        u = [values[0]]
        for v in values[1:]:
            u.append(u[-1] + wrap(v - u[-1]))
        return max(u) - min(u)

    out = {
        'samples': len(rows),
        'chassis_yaw_rate': stats(rates),
        'gimbal_yaw_span_deg': math.degrees(unwrap_span(gyaw)),
        'gimbal_yaw_pitch_samples': len(jrows),
        'age_ms_max': max((r['age_ms'] for r in rows if math.isfinite(r.get('age_ms', float('nan')))), default=None),
    }
    if gyaw:
        out['gimbal_yaw_mean_deg'] = math.degrees(sum(gyaw) / len(gyaw))
    if target_yaw is not None:
        errs = [math.degrees(wrap(r['gimbal_yaw'] - target_yaw)) for r in rows
                if math.isfinite(r.get('gimbal_yaw', float('nan')))]
        abs_errs = [abs(e) for e in errs]
        out['target_yaw_deg'] = math.degrees(target_yaw)
        out['bias_deg'] = {'mean': sum(errs) / len(errs), 'min': min(errs), 'max': max(errs)} if errs else None
        out['abs_err_deg'] = {'mean': sum(abs_errs) / len(abs_errs),
                              'max': max(abs_errs),
                              'p95': sorted(abs_errs)[min(len(abs_errs)-1, int(0.95*(len(abs_errs)-1)))]} if abs_errs else None
    if target_pitch is not None and jrows:
        perr = [math.degrees(r['pitch'] - target_pitch) for r in jrows if r.get('pitch') is not None]
        out['pitch_bias_deg'] = {'mean': sum(perr) / len(perr),
                                 'max_abs': max(abs(x) for x in perr)} if perr else None
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--observer-script', required=True)
    ap.add_argument('--out', default='/tmp/gimbal_vision_spin_sweep/summary.json')
    args = ap.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    driver_log = open(out.parent / 'driver.log', 'w', encoding='utf-8')
    observer_log = open(out.parent / 'observer.log', 'w', encoding='utf-8')
    driver = observer = None
    node = None
    rclpy.init()
    try:
        driver = subprocess.Popen(
            ['ros2', 'launch', 'standard_robot_pp_ros2',
             'standard_robot_pp_ros2.launch.py',
             'use_gimbal_manager:=False', 'use_robot_description:=False',
             'use_respawn:=False'],
            stdout=driver_log, stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(1.0)
        observer = subprocess.Popen(
            [sys.executable, args.observer_script,
             '--publish-rate', '20.0', '--log-rate', '0.0'],
            stdout=observer_log, stderr=subprocess.STDOUT, start_new_session=True)
        node = TestNode()
        zero_period = 0.04
        mode_period = 0.10
        next_zero = time.monotonic()
        next_mode = time.monotonic()
        mode_value = 2

        def spin(duration, target=None, gimbal_period=0.05, publish_gimbal=False):
            nonlocal next_zero, next_mode
            end = time.monotonic() + duration
            next_gimbal = time.monotonic()
            while time.monotonic() < end:
                now = time.monotonic()
                if now >= next_zero:
                    node.zero_cmd()
                    next_zero += zero_period
                if now >= next_mode:
                    node.mode(mode_value)
                    next_mode += mode_period
                if publish_gimbal and target is not None and now >= next_gimbal:
                    node.gimbal(target[0], target[1])
                    next_gimbal += gimbal_period
                rclpy.spin_once(node, timeout_sec=0.005)

        # Wait for valid serial telemetry.
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_zero:
                node.zero_cmd()
                next_zero += zero_period
            if now >= next_mode:
                node.mode(2)
                next_mode += mode_period
            rclpy.spin_once(node, timeout_sec=0.005)
            if (any(math.isfinite(s.get('chassis_yaw_rate', float('nan')))
                    and s.get('age_ms', 999) < 500 for s in node.obs_samples[-10:])
                    and node.latest_pitch is not None):
                break
        else:
            raise RuntimeError('no valid gimbal/joint telemetry from driver')

        def current_yaw_pitch():
            rows = [r for r in node.obs_samples if math.isfinite(r.get('gimbal_yaw', float('nan')))]
            yaw = rows[-1]['gimbal_yaw'] if rows else 0.0
            pitch = node.latest_pitch if node.latest_pitch is not None else 0.0
            return yaw, pitch

        # Spin up at 3 rad/s.
        spin(3.2)
        yaw0, pitch0 = current_yaw_pitch()
        target_pos = wrap(yaw0 + 0.35)
        # Move to target_pos at 3 rad/s and settle.
        spin(0.5, (target_pos, pitch0), publish_gimbal=True)
        spin(1.5, (target_pos, pitch0), publish_gimbal=True)
        tc = time.monotonic()
        mode2_pos = phase_summary(node, tc - 1.0, tc, target_pos, pitch0)

        # Ramp to 8 rad/s while continuing to hold target_pos.
        ramp_start = time.monotonic()
        mode_value = 4
        spin(4.5, (target_pos, pitch0), publish_gimbal=True)
        ramp_end = time.monotonic()
        mode4_pos = phase_summary(node, ramp_end - 1.2, ramp_end, target_pos, pitch0)

        # Error vs chassis yaw rate during the ramp (nearest obs samples).
        bins = [(0.0, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 4.0), (4.0, 5.0),
                (5.0, 6.0), (6.0, 7.0), (7.0, 8.5)]
        speed_scan = []
        for lo, hi in bins:
            errs = []
            rates = []
            for r in node.obs_samples:
                if not (ramp_start <= r['t'] <= ramp_end):
                    continue
                rate = r.get('chassis_yaw_rate')
                yaw = r.get('gimbal_yaw')
                if (rate is None or yaw is None or
                        not (math.isfinite(rate) and math.isfinite(yaw))):
                    continue
                if lo <= rate < hi:
                    errs.append(math.degrees(wrap(yaw - target_pos)))
                    rates.append(rate)
            if errs:
                speed_scan.append({
                    'rate_lo': lo, 'rate_hi': hi, 'n': len(errs),
                    'rate_mean': sum(rates) / len(rates),
                    'bias_deg_mean': sum(errs) / len(errs),
                    'bias_deg_abs_mean': sum(abs(e) for e in errs) / len(errs),
                    'bias_deg_std': math.sqrt(sum((e - sum(errs)/len(errs))**2 for e in errs) / len(errs)),
                })

        # Step target backward 0.35 rad at 8 rad/s.
        target_neg = wrap(target_pos - 0.35)
        spin(0.5, (target_neg, pitch0), publish_gimbal=True)
        spin(1.8, (target_neg, pitch0), publish_gimbal=True)
        tn = time.monotonic()
        mode4_neg = phase_summary(node, tn - 1.0, tn, target_neg, pitch0)

        # Step back to target_pos at 8 rad/s.
        spin(0.5, (target_pos, pitch0), publish_gimbal=True)
        spin(1.8, (target_pos, pitch0), publish_gimbal=True)
        tp = time.monotonic()
        mode4_pos2 = phase_summary(node, tp - 1.0, tp, target_pos, pitch0)

        # Release gimbal command and stop spin.
        spin(1.2, None, publish_gimbal=False)
        mode_value = 0
        spin(0.8)

        summary = {
            'targets_deg': {
                'target_pos': math.degrees(target_pos),
                'target_neg': math.degrees(target_neg),
            },
            'phases': {
                'mode2_pos': mode2_pos,
                'mode4_pos': mode4_pos,
                'mode4_neg': mode4_neg,
                'mode4_pos2': mode4_pos2,
            },
            'speed_scan': speed_scan,
            'no_cmd_shoot_published': True,
            'gimbal_cmd_count': len(node.gimbal_cmd_samples),
        }
        (out).write_text(json.dumps(summary, indent=2) + '\n')
        (out.parent / 'samples.json').write_text(json.dumps({
            'obs': node.obs_samples,
            'joint': node.joint_samples,
            'gimbal_cmds': node.gimbal_cmd_samples,
        }, indent=1) + '\n')
        print(json.dumps(summary, indent=2), flush=True)
        return 0
    finally:
        try:
            if node is not None:
                end = time.monotonic() + 0.5
                while time.monotonic() < end:
                    node.zero_cmd()
                    m = ModeUInt8(); m.data = 0
                    node.mode_pub.publish(m)
                    rclpy.spin_once(node, timeout_sec=0.01)
                    time.sleep(0.02)
        except Exception:
            pass
        stop_proc(observer)
        stop_proc(driver)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for f in (driver_log, observer_log):
            try:
                f.close()
            except Exception:
                pass


if __name__ == '__main__':
    sys.exit(main())
