#!/usr/bin/env python3
"""Stationary real-robot test of the ROS2 auto-aim node.

Phases:
  * mode 2 (3 rad/s) with /decision/autoaim_enable=false: no /cmd_gimbal_joint
    from auto-aim, gimbal holds its world angle.
  * publish /decision/autoaim_enable=true: auto-aim starts Searcher yaw sweep
    (or tracks a real target if the camera sees one).
  * release enable: auto-aim stops publishing gimbal commands.

Safety: publishes zero /cmd_vel, never publishes /cmd_shoot, and monitors the
number of /cmd_shoot messages / publishers.  The auto-aim node itself has no
/cmd_shoot publisher.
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
from std_msgs.msg import Bool, Float64MultiArray, String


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
        super().__init__('autoaim_real_search_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(ModeUInt8, '/cmd_mode_request', 10)
        self.enable_pub = self.create_publisher(Bool, '/decision/autoaim_enable', 10)
        self.obs = []
        self.statuses = []
        self.engaged_msgs = []
        self.gimbal_cmds = []
        self.cmd_shoot_msgs = []
        self.create_subscription(Float64MultiArray, '/chassis_observation', self.on_obs, 50)
        self.create_subscription(JointState, '/serial/gimbal_joint_state', self.on_joint, 50)
        self.create_subscription(JointState, '/cmd_gimbal_joint', self.on_cmd_gimbal, 50)
        self.create_subscription(Bool, '/autoaim/engaged', self.on_engaged, 20)
        self.create_subscription(String, '/autoaim/status', self.on_status_str, 20)
        self.create_subscription(ModeUInt8, '/cmd_shoot', self.on_cmd_shoot, 10)
        self.latest_joint = None

    def on_obs(self, msg):
        row = {'t': time.monotonic()}
        for name, idx in OBS_INDEX.items():
            row[name] = float(msg.data[idx]) if idx < len(msg.data) else float('nan')
        self.obs.append(row)

    def on_joint(self, msg):
        d = {}
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                d[name] = float(msg.position[i])
        self.latest_joint = {'t': time.monotonic(), **d}

    def on_cmd_gimbal(self, msg):
        d = {}
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                d[name] = float(msg.position[i])
        self.gimbal_cmds.append({'t': time.monotonic(), **d})

    def on_engaged(self, msg):
        self.engaged_msgs.append({'t': time.monotonic(), 'data': bool(msg.data)})

    def on_status_str(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        data['_recv_t'] = time.monotonic()
        self.statuses.append(data)

    def on_cmd_shoot(self, msg):
        self.cmd_shoot_msgs.append({'t': time.monotonic(), 'data': int(msg.data)})


def unwrap_series(rows, key):
    vals = [r[key] for r in rows if math.isfinite(r.get(key, float('nan')))]
    if not vals:
        return []
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap(v - out[-1]))
    return out


def summary_phase(node, start, end):
    obs = [r for r in node.obs if start <= r['t'] <= end]
    sts = [s for s in node.statuses if start <= s['_recv_t'] <= end]
    cmds = [c for c in node.gimbal_cmds if start <= c['t'] <= end]
    en = [e for e in node.engaged_msgs if start <= e['t'] <= end]
    uyaw = unwrap_series(obs, 'gimbal_yaw')
    rates = [r['chassis_yaw_rate'] for r in obs
             if math.isfinite(r.get('chassis_yaw_rate', float('nan')))]
    out = {
        'obs_samples': len(obs),
        'status_samples': len(sts),
        'gimbal_cmd_count': len(cmds),
        'engaged_samples': len(en),
        'engaged_true': sum(1 for e in en if e['data']),
        'chassis_yaw_rate_mean': sum(rates) / len(rates) if rates else None,
        'gimbal_yaw_unwrapped_deg': (math.degrees(max(uyaw) - min(uyaw)) if len(uyaw) > 1 else 0.0),
        'gimbal_yaw_unwrapped_delta_deg': (math.degrees(uyaw[-1] - uyaw[0]) if len(uyaw) > 1 else 0.0),
    }
    if sts:
        out['enabled_any'] = any(s.get('enabled') for s in sts)
        out['control_any'] = any(s.get('control') for s in sts)
        out['search_any'] = any(s.get('search_active') for s in sts)
        out['target_present_any'] = any(s.get('target_present') for s in sts)
        out['engaged_any'] = any(s.get('engaged') for s in sts)
        out['max_detections'] = max(int(s.get('detections', 0)) for s in sts)
        out['max_raw_detections'] = max(int(s.get('raw_detections', 0)) for s in sts)
        out['tracker_states'] = sorted({str(s.get('tracker_state', '')) for s in sts})
        out['gimbal_valid_any'] = any(s.get('gimbal_valid') for s in sts)
        out['first_status'] = sts[0]
        out['last_status'] = sts[-1]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--observer-script', required=True)
    ap.add_argument('--autoaim-node', default='/home/paimiomio/sp_vision_25/build_ros2/autoaim_ros2_node')
    ap.add_argument('--autoaim-cwd', default='/home/paimiomio/sp_vision_25')
    ap.add_argument('--config', default='/home/paimiomio/sp_vision_25/configs/standard3.yaml')
    ap.add_argument('--out', default='/tmp/autoaim_real_search/summary.json')
    ap.add_argument('--snapshot-prefix', default='')
    ap.add_argument('--video-path', default='')
    ap.add_argument('--video-start', type=int, default=0)
    ap.add_argument('--video-end', type=int, default=0)
    ap.add_argument('--video-loop', action='store_true')
    ap.add_argument('--enabled-duration', type=float, default=10.0)
    ap.add_argument('--disabled-duration', type=float, default=3.0)
    args = ap.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    driver_log = open(out.parent / 'driver.log', 'w', encoding='utf-8')
    observer_log = open(out.parent / 'observer.log', 'w', encoding='utf-8')
    autoaim_log = open(out.parent / 'autoaim.log', 'w', encoding='utf-8')
    driver = observer = autoaim = None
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
        autoaim_cmd = [args.autoaim_node, '--ros-args', '-p', f'config_path:={args.config}']
        if args.snapshot_prefix:
            autoaim_cmd += ['-p', f'snapshot_prefix:={args.snapshot_prefix}']
        if args.video_path:
            autoaim_cmd += ['-p', f'video_path:={args.video_path}',
                            '-p', f'video_start_frame:={args.video_start}',
                            '-p', f'video_end_frame:={args.video_end}',
                            '-p', f'video_loop:={str(args.video_loop).lower()}']
        autoaim = subprocess.Popen(
            autoaim_cmd,
            cwd=args.autoaim_cwd,
            stdout=autoaim_log, stderr=subprocess.STDOUT, start_new_session=True)
        node = TestNode()

        zero_period = 0.04
        mode_period = 0.10
        enable_period = 0.10
        next_zero = time.monotonic()
        next_mode = time.monotonic()
        next_enable = time.monotonic()
        mode_value = 2
        enable_value = False

        def spin(duration):
            nonlocal next_zero, next_mode, next_enable
            end = time.monotonic() + duration
            while time.monotonic() < end:
                now = time.monotonic()
                if now >= next_zero:
                    node.cmd_pub.publish(Twist())
                    next_zero += zero_period
                if now >= next_mode:
                    m = ModeUInt8(); m.data = mode_value
                    node.mode_pub.publish(m)
                    next_mode += mode_period
                if now >= next_enable:
                    b = Bool(); b.data = enable_value
                    node.enable_pub.publish(b)
                    next_enable += enable_period
                rclpy.spin_once(node, timeout_sec=0.005)

        # Wait for valid serial telemetry + autoaim status.
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            spin(0.4)
            if (any(math.isfinite(s.get('chassis_yaw_rate', float('nan')))
                    and s.get('age_ms', 999) < 500 for s in node.obs[-10:])
                    and len(node.statuses) >= 5):
                break
        else:
            raise RuntimeError('no valid telemetry/status from driver or autoaim node')

        t_disabled_start = time.monotonic()
        spin(args.disabled_duration)
        t_disabled_end = time.monotonic()
        disabled = summary_phase(node, t_disabled_start, t_disabled_end)

        enable_value = True
        t_enabled_start = time.monotonic()
        spin(args.enabled_duration)
        t_enabled_end = time.monotonic()
        enabled = summary_phase(node, t_enabled_start, t_enabled_end)

        enable_value = False
        t_release_start = time.monotonic()
        spin(2.0)
        t_release_end = time.monotonic()
        release = summary_phase(node, t_release_start, t_release_end)

        mode_value = 0
        spin(0.8)

        summary = {
            'phases': {
                'disabled_mode2': disabled,
                'enabled_search_mode2': enabled,
                'released_mode2': release,
            },
            'cmd_shoot_message_count': len(node.cmd_shoot_msgs),
            'cmd_shoot_publishers': node.count_publishers('/cmd_shoot'),
            'autoaim_engaged_true_samples': sum(1 for e in node.engaged_msgs if e['data']),
            'no_cmd_shoot_published_by_test': True,
            'pass': bool(
                disabled['gimbal_cmd_count'] == 0 and
                not disabled.get('enabled_any', False) and
                enabled.get('gimbal_cmd_count', 0) > 10 and
                enabled.get('enabled_any', False) and
                enabled.get('gimbal_valid_any', False) and
                len(node.cmd_shoot_msgs) == 0
            ),
        }
        out.write_text(json.dumps(summary, indent=2) + '\n')
        (out.parent / 'statuses.json').write_text(json.dumps(node.statuses, indent=1) + '\n')
        (out.parent / 'obs.json').write_text(json.dumps(node.obs, indent=1) + '\n')
        print(json.dumps(summary, indent=2), flush=True)
        return 0
    finally:
        try:
            if node is not None:
                end = time.monotonic() + 0.5
                while time.monotonic() < end:
                    node.cmd_pub.publish(Twist())
                    m = ModeUInt8(); m.data = 0
                    node.mode_pub.publish(m)
                    b = Bool(); b.data = False
                    node.enable_pub.publish(b)
                    rclpy.spin_once(node, timeout_sec=0.01)
                    time.sleep(0.02)
        except Exception:
            pass
        stop_proc(autoaim)
        stop_proc(observer)
        stop_proc(driver)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for f in (driver_log, observer_log, autoaim_log):
            try:
                f.close()
            except Exception:
                pass


if __name__ == '__main__':
    sys.exit(main())
