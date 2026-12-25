#!/usr/bin/env python3
"""Stationary real-robot test: vision gimbal takeover during small-spin.

Safety: publishes zero /cmd_vel, never publishes /cmd_shoot (so friction wheels
and trigger must stay uncontrolled even if target logic were running), drives
/cmd_mode_request 2 -> 4 -> 0, and publishes /cmd_gimbal_joint only in the
explicit test windows. Driver + chassis_observer are started/stopped here.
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
        super().__init__('gimbal_vision_spin_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(ModeUInt8, '/cmd_mode_request', 10)
        self.gimbal_pub = self.create_publisher(JointState, '/cmd_gimbal_joint', 10)
        self.obs_samples = []
        self.joint_samples = []
        self.cmd_mode_samples = []
        self.latest_pitch = None
        self.create_subscription(Float64MultiArray, '/chassis_observation', self.on_obs, 50)
        self.create_subscription(JointState, '/serial/gimbal_joint_state', self.on_joint, 50)
        self.create_subscription(ModeUInt8, '/cmd_mode_request', self.on_cmd_mode, 50)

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

    def on_cmd_mode(self, msg):
        self.cmd_mode_samples.append({'t': time.monotonic(), 'mode': int(msg.data)})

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


def stats(values):
    if not values:
        return None
    s = sorted(values)
    return {'n': len(s), 'mean': sum(s) / len(s), 'min': s[0], 'max': s[-1],
            'p95': s[min(len(s) - 1, int(0.95 * (len(s) - 1)))]}


def unwrap_span(values):
    if not values:
        return 0.0
    u = [values[0]]
    for v in values[1:]:
        u.append(u[-1] + wrap(v - u[-1]))
    return max(u) - min(u)


def phase_summary(node, start, end, target_yaw=None, target_pitch=None):
    rows = [r for r in node.obs_samples if start <= r['t'] <= end]
    jrows = [r for r in node.joint_samples if start <= r['t'] <= end and r.get('yaw') is not None]
    if not rows:
        return {'samples': 0}
    gyaw = [r['gimbal_yaw'] for r in rows if math.isfinite(r.get('gimbal_yaw', float('nan')))]
    rates = [r['chassis_yaw_rate'] for r in rows if math.isfinite(r.get('chassis_yaw_rate', float('nan')))]
    gyaw_rate = [r['gimbal_yaw_rate'] for r in rows if math.isfinite(r.get('gimbal_yaw_rate', float('nan')))]
    out = {
        'samples': len(rows),
        'chassis_yaw_rate': stats(rates),
        'gimbal_yaw_rate': stats(gyaw_rate),
        'gimbal_yaw_span_deg': math.degrees(unwrap_span(gyaw)),
        'gimbal_yaw_pitch_samples': len(jrows),
        'age_ms_max': max((r['age_ms'] for r in rows if math.isfinite(r.get('age_ms', float('nan')))), default=None),
    }
    if gyaw:
        out['gimbal_yaw_mean_deg'] = math.degrees(sum(gyaw) / len(gyaw))
    if target_yaw is not None:
        err = [abs(wrap(r['gimbal_yaw'] - target_yaw)) for r in rows
               if math.isfinite(r.get('gimbal_yaw', float('nan')))]
        out['target_yaw_deg'] = math.degrees(target_yaw)
        out['yaw_err_deg'] = {'mean': math.degrees(sum(err) / len(err)),
                              'max': math.degrees(max(err)),
                              'p95': math.degrees(sorted(err)[min(len(err)-1, int(0.95*(len(err)-1)))])} if err else None
    if target_pitch is not None and jrows:
        perr = [abs(r['pitch'] - target_pitch) for r in jrows if r.get('pitch') is not None]
        out['pitch_err_deg'] = {'mean': sum(perr) / len(perr) * 180.0 / math.pi,
                                'max': max(perr) * 180.0 / math.pi} if perr else None
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--observer-script', required=True)
    ap.add_argument('--out', default='/tmp/gimbal_vision_spin_test/summary.json')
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

        # A: mode2 spin, no vision command -> firmware world-angle hold.
        spin(3.2)
        hold2_start = time.monotonic()
        spin(1.4)
        hold2_end = time.monotonic()
        hold2 = phase_summary(node, hold2_start, hold2_end)
        hold2_start_yaw_pitch = current_yaw_pitch()

        # B: mode2 spin, vision gimbal step +0.35 rad (keep pitch).
        yaw0, pitch0 = current_yaw_pitch()
        target2 = wrap(yaw0 + 0.35)
        # include raw enough phase snapshot for post-mortem
        spin(0.3, (target2, pitch0), publish_gimbal=True)
        spin(1.8, (target2, pitch0), publish_gimbal=True)
        tc = time.monotonic()
        step2 = phase_summary(node, tc - 1.0, tc, target2, pitch0)

        # C: stop vision command -> driver NaN -> firmware auto hold again.
        spin(1.1)
        td_end = time.monotonic()
        hold2_release = phase_summary(node, td_end - 0.8, td_end)

        # D: mode4 (8 rad/s) hold with no vision command.
        mode_value = 4
        spin(2.6)
        de = time.monotonic()
        hold8 = phase_summary(node, de - 1.2, de)

        # E: mode4 + vision gimbal target +0.35 rad from current.
        yaw1, pitch1 = current_yaw_pitch()
        target4 = wrap(yaw1 + 0.35)
        spin(0.3, (target4, pitch1), publish_gimbal=True)
        spin(3.6, (target4, pitch1), publish_gimbal=True)
        te = time.monotonic()
        step8 = phase_summary(node, te - 1.2, te, target4, pitch1)
        step8_early = phase_summary(node, te - 3.6, te - 2.4, target4, pitch1)

        # F: stop vision command -> hold, then release.
        spin(1.2)
        tf_end = time.monotonic()
        hold8_release = phase_summary(node, tf_end - 0.8, tf_end)

        mode_value = 0
        spin(0.8)

        def spin_mean(ph):
            s = ph.get('chassis_yaw_rate')
            return s['mean'] if s else float('nan')

        summary = {
            'phases': {
                'hold_mode2': hold2,
                'step_mode2': step2,
                'release_mode2': hold2_release,
                'hold_mode4': hold8,
                'step_mode4': step8,
                'step_mode4_early': step8_early,
                'release_mode4': hold8_release,
            },
            'spin_means': {
                'hold_mode2': spin_mean(hold2),
                'step_mode2': spin_mean(step2),
                'hold_mode4': spin_mean(hold8),
                'step_mode4': spin_mean(step8),
            },
            'no_cmd_shoot_published': True,
            'cmd_mode_events': node.cmd_mode_samples[-20:],
        }
        # Basic assertions: spins remain active and vision steps reduce error.
        def err(ph):
            e = ph.get('yaw_err_deg')
            return e['mean'] if e else float('inf')
        summary['pass'] = bool(
            abs(summary['spin_means']['hold_mode2'] - 3.0) <= 0.8 and
            abs(summary['spin_means']['step_mode2'] - 3.0) <= 0.8 and
            abs(summary['spin_means']['hold_mode4'] - 8.0) <= 0.8 and
            abs(summary['spin_means']['step_mode4'] - 8.0) <= 0.8 and
            hold2.get('gimbal_yaw_span_deg', 999) <= 8.0 and
            hold8.get('gimbal_yaw_span_deg', 999) <= 8.0 and
            err(step2) <= 5.0 and err(step8) <= 5.0
        )
        (out).write_text(json.dumps(summary, indent=2) + '\n')
        (out.parent / 'samples.json').write_text(json.dumps({
            'obs': node.obs_samples,
            'joint': node.joint_samples,
        }, indent=1) + '\n')
        print(json.dumps(summary, indent=2), flush=True)
        return 0 if summary['pass'] else 1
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
