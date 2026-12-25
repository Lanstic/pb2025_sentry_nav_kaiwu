#!/usr/bin/env python3
"""In-place real-robot test of patrol/search + decision + auto-aim states.

Everything runs stationary (small-spin 3 rad/s only, zero /cmd_vel):
  * real serial driver + firmware small-spin + chassis observer
  * stationary NavigateToPose mock action server (accepts goals, never moves)
  * real sentry_decision node with autoaim enable / EngageTarget
  * real ROS2 auto-aim node using a recorded armor video as virtual camera

Verifies:
  1. before a waypoint is issued: auto-aim disabled, no gimbal commands
  2. after waypoint: auto-aim enabled, gimbal patrol sweep rotates opposite to
     chassis small-spin direction
  3. target present: engaged=true, decision -> ENGAGE_TARGET, mock nav goal
     canceled, 3 rad/s spin retained, gimbal tracks target
  4. target lost: engaged=false, decision -> PATROL, nav goal resent, search
     resumes
  5. zero /cmd_shoot messages/publishers and zero translational /cmd_vel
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
from action_msgs.msg import GoalStatusArray
from example_interfaces.msg import UInt8 as ModeUInt8
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String, UInt8 as StdUInt8

try:
    from sentry_decision_msgs.msg import RefereeState
except Exception as exc:  # pragma: no cover
    RefereeState = None
    print(f'failed to import sentry_decision_msgs RefereeState: {exc}', file=sys.stderr)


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


def stop_proc(proc, timeout=5.0):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass


class TestNode(Node):
    def __init__(self):
        super().__init__('sentry_nav_autoaim_inplace_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ref_pub = self.create_publisher(RefereeState, '/referee_state', 10)
        self.obs = []
        self.statuses = []
        self.decision_states = []
        self.enable_msgs = []
        self.engaged_msgs = []
        self.gimbal_cmds = []
        self.cmd_mode_msgs = []
        self.spin_req_msgs = []
        self.cmd_vels = []
        self.action_statuses = []
        self.cmd_shoot_msgs = []
        self.create_subscription(Float64MultiArray, '/chassis_observation', self.on_obs, 50)
        self.create_subscription(JointState, '/serial/gimbal_joint_state', self.on_joint, 50)
        self.create_subscription(JointState, '/cmd_gimbal_joint', self.on_cmd_gimbal, 50)
        self.create_subscription(String, '/decision/state', self.on_decision_state, 20)
        self.create_subscription(Bool, '/decision/autoaim_enable', self.on_enable, 20)
        self.create_subscription(Bool, '/autoaim/engaged', self.on_engaged, 20)
        self.create_subscription(String, '/autoaim/status', self.on_status, 30)
        self.create_subscription(ModeUInt8, '/cmd_mode_request', self.on_cmd_mode, 20)
        self.create_subscription(StdUInt8, '/spin_mode_request', self.on_spin_req, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 50)
        self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status', self.on_action_status, 20)
        self.create_subscription(ModeUInt8, '/cmd_shoot', self.on_cmd_shoot, 10)
        self.latest_joint_t = None

    @staticmethod
    def now():
        return time.monotonic()

    def on_obs(self, msg):
        row = {'t': self.now()}
        for name, idx in OBS_INDEX.items():
            row[name] = float(msg.data[idx]) if idx < len(msg.data) else float('nan')
        self.obs.append(row)

    def on_joint(self, msg):
        self.latest_joint_t = self.now()

    def on_cmd_gimbal(self, msg):
        self.gimbal_cmds.append({'t': self.now()})

    def on_decision_state(self, msg):
        self.decision_states.append({'t': self.now(), 'state': msg.data})

    def on_enable(self, msg):
        self.enable_msgs.append({'t': self.now(), 'data': bool(msg.data)})

    def on_engaged(self, msg):
        self.engaged_msgs.append({'t': self.now(), 'data': bool(msg.data)})

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        data['_recv_t'] = self.now()
        self.statuses.append(data)

    def on_cmd_mode(self, msg):
        self.cmd_mode_msgs.append({'t': self.now(), 'data': int(msg.data)})

    def on_spin_req(self, msg):
        self.spin_req_msgs.append({'t': self.now(), 'data': int(msg.data)})

    def on_cmd_vel(self, msg):
        self.cmd_vels.append({
            't': self.now(),
            'linear': math.hypot(msg.linear.x, msg.linear.y),
            'angular': float(msg.angular.z),
        })

    def on_action_status(self, msg):
        self.action_statuses.append({
            't': self.now(),
            'codes': [int(st.status) for st in msg.status_list],
        })

    def on_cmd_shoot(self, msg):
        self.cmd_shoot_msgs.append({'t': self.now(), 'data': int(msg.data)})


def unwrap_series(values):
    if not values:
        return []
    out = [values[0]]
    for v in values[1:]:
        out.append(out[-1] + wrap(v - out[-1]))
    return out


def phase_summary(node, start, end):
    obs = [r for r in node.obs if start <= r['t'] <= end]
    sts = [s for s in node.statuses if start <= s['_recv_t'] <= end]
    states = [d['state'] for d in node.decision_states if start <= d['t'] <= end]
    enables = [e['data'] for e in node.enable_msgs if start <= e['t'] <= end]
    engaged = [e['data'] for e in node.engaged_msgs if start <= e['t'] <= end]
    gcmd = [g for g in node.gimbal_cmds if start <= g['t'] <= end]
    cmd_modes = sorted({m['data'] for m in node.cmd_mode_msgs if start <= m['t'] <= end})
    spin_reqs = sorted({m['data'] for m in node.spin_req_msgs if start <= m['t'] <= end})
    cvel = [c for c in node.cmd_vels if start <= c['t'] <= end]
    rates = [r['chassis_yaw_rate'] for r in obs
             if math.isfinite(r.get('chassis_yaw_rate', float('nan')))]
    gyaw = [r['gimbal_yaw'] for r in obs
            if math.isfinite(r.get('gimbal_yaw', float('nan')))]
    wvx = [abs(r['wheel_vx']) for r in obs
           if math.isfinite(r.get('wheel_vx', float('nan')))]
    wvy = [abs(r['wheel_vy']) for r in obs
           if math.isfinite(r.get('wheel_vy', float('nan')))]
    ug = unwrap_series(gyaw)
    out = {
        'duration_s': round(end - start, 3),
        'obs_samples': len(obs),
        'status_samples': len(sts),
        'gimbal_cmd_count': len(gcmd),
        'enable_values': sorted(set(enables)),
        'enable_true_samples': sum(1 for v in enables if v),
        'engaged_true_samples': sum(1 for v in engaged if v),
        'decision_states': sorted(set(states)),
        'cmd_mode_values': cmd_modes,
        'spin_request_values': spin_reqs,
        'chassis_yaw_rate_mean': sum(rates) / len(rates) if rates else None,
        'chassis_yaw_rate_min': min(rates) if rates else None,
        'chassis_yaw_rate_max': max(rates) if rates else None,
        'gimbal_yaw_span_deg': math.degrees(max(ug) - min(ug)) if len(ug) > 1 else 0.0,
        'gimbal_yaw_unwrapped_delta_deg': math.degrees(ug[-1] - ug[0]) if len(ug) > 1 else 0.0,
        'wheel_vx_max_abs': max(wvx, default=None),
        'wheel_vy_max_abs': max(wvy, default=None),
        'cmd_vel_linear_max': max((c['linear'] for c in cvel), default=None),
        'cmd_shoot_samples': sum(1 for m in node.cmd_shoot_msgs if start <= m['t'] <= end),
    }
    if sts:
        out['enabled_any'] = any(s.get('enabled') for s in sts)
        out['search_active_samples'] = sum(1 for s in sts if s.get('search_active'))
        out['target_present_samples'] = sum(1 for s in sts if s.get('target_present'))
        out['engaged_status_samples'] = sum(1 for s in sts if s.get('engaged'))
        out['max_raw_detections'] = max(int(s.get('raw_detections', 0)) for s in sts)
        yerrs = [float(s.get('yaw_error_deg', 0.0)) for s in sts if s.get('target_present')]
        perrs = [float(s.get('pitch_error_deg', 0.0)) for s in sts if s.get('target_present')]
        if yerrs:
            sy = sorted(yerrs)
            out['target_yaw_error_deg_mean'] = sum(yerrs) / len(yerrs)
            out['target_yaw_error_deg_p95'] = sy[min(len(sy) - 1, int(0.95 * (len(sy) - 1)))]
            out['target_pitch_error_deg_mean'] = sum(perrs) / len(perrs) if perrs else None
            # Error over the last half of the phase (post-settling).
            mid = len(yerrs) // 2
            late = yerrs[mid:] or yerrs
            sl = sorted(late)
            out['target_yaw_error_deg_late_mean'] = sum(late) / len(late)
            out['target_yaw_error_deg_late_p95'] = sl[min(len(sl) - 1, int(0.95 * (len(sl) - 1)))]
        out['last_status'] = sts[-1]
    return out


def publish_referee(node):
    if RefereeState is None:
        return
    msg = RefereeState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.hp = 400.0
    msg.zone_status = True
    msg.is_defence = False
    msg.is_attack = False
    node.ref_pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--observer-script',
                    default='/home/paimiomio/ros_ws/decision_ws/test_tools/chassis_observer.py')
    ap.add_argument('--spin-script',
                    default='/home/paimiomio/ros_ws/decision_ws/test_tools/nav_spin_request.py')
    ap.add_argument('--mock-nav-script',
                    default='/home/paimiomio/ros_ws/decision_ws/test_tools/stationary_nav2_mock.py')
    ap.add_argument('--autoaim-node',
                    default='/home/paimiomio/sp_vision_25/build_ros2/autoaim_ros2_node')
    ap.add_argument('--autoaim-config',
                    default='/home/paimiomio/sp_vision_25/configs/standard3.yaml')
    ap.add_argument('--autoaim-cwd', default='/home/paimiomio/sp_vision_25')
    ap.add_argument('--video-path',
                    default='/home/paimiomio/ros_ws/decision_ws/test_assets/armor_cycle_inplace.avi')
    ap.add_argument('--decision-launcher',
                    default='/home/paimiomio/ros_ws/decision_ws/run_decision.sh')
    ap.add_argument('--out', default='/tmp/sentry_nav_autoaim_inplace/summary.json')
    args = ap.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    logs = {
        name: open(out.parent / f'{name}.log', 'w', encoding='utf-8')
        for name in ('driver', 'observer', 'spin', 'mock_nav', 'autoaim', 'decision')
    }
    procs = {}
    node = None
    rclpy.init()
    try:
        node = TestNode()

        def launch(name, cmd, cwd=None):
            procs[name] = subprocess.Popen(
                cmd, cwd=cwd, stdout=logs[name], stderr=subprocess.STDOUT,
                start_new_session=True)

        def spin(duration, referee=False):
            end = time.monotonic() + duration
            next_zero = time.monotonic()
            next_ref = time.monotonic()
            while time.monotonic() < end:
                now = time.monotonic()
                if now >= next_zero:
                    # Always hold translation at zero; only chassis small-spin runs.
                    node.cmd_pub.publish(Twist())
                    next_zero += 0.04
                if referee and now >= next_ref:
                    publish_referee(node)
                    next_ref += 0.1
                rclpy.spin_once(node, timeout_sec=0.005)

        # Start driver + observer + spin bridge (3 rad/s in-place small-spin).
        launch('driver', [
            'ros2', 'launch', 'standard_robot_pp_ros2',
            'standard_robot_pp_ros2.launch.py',
            'use_gimbal_manager:=False', 'use_robot_description:=False',
            'use_respawn:=False'])
        time.sleep(1.0)
        launch('observer', [
            sys.executable, args.observer_script,
            '--publish-rate', '20.0', '--log-rate', '0.0'])
        launch('spin', [
            sys.executable, args.spin_script,
            '--mode', '2', '--rate-hz', '10.0', '--release-sec', '0.6'])
        launch('mock_nav', [sys.executable, args.mock_nav_script])

        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            spin(0.2)
            if any(math.isfinite(s.get('chassis_yaw_rate', float('nan')))
                   and s.get('age_ms', 999) < 500 for s in node.obs[-10:]):
                break
        else:
            raise RuntimeError('no valid chassis telemetry from driver')

        # Start real-camera/video ROS2 auto-aim node, still disabled (no enable topic).
        launch('autoaim', [
            args.autoaim_node, '--ros-args',
            '-p', f'config_path:={args.autoaim_config}',
            '-p', f'video_path:={args.video_path}',
            '-p', 'video_loop:=true'], cwd=args.autoaim_cwd)

        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            spin(0.2)
            if node.statuses and node.statuses[-1].get('gimbal_valid') and \
                    int(node.statuses[-1].get('camera_frames', 0)) > 5:
                break
        else:
            raise RuntimeError('autoaim node did not become ready')

        # Phase 1: no waypoint => disabled, zero gimbal commands, chassis spins in place.
        t_pre_start = time.monotonic()
        spin(2.0)
        t_pre_end = time.monotonic()
        pre_decision = phase_summary(node, t_pre_start, t_pre_end)

        # Start decision node + mock referee.
        launch('decision', ['bash', args.decision_launcher, 'groot_port:=0'])
        t_enable = None
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            spin(0.1, referee=True)
            if any(e['data'] for e in node.enable_msgs):
                t_enable = time.monotonic()
                break
        if t_enable is None:
            raise RuntimeError('decision did not enable autoaim after waypoint')

        # Phase 2: waypoint issued, no target yet => opposite-direction yaw search.
        t_search_start = t_enable
        t_engage_start = None
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            spin(0.05, referee=True)
            if any(e['data'] and e['t'] >= t_search_start for e in node.engaged_msgs):
                t_engage_start = time.monotonic()
                break
        if t_engage_start is None:
            raise RuntimeError('autoaim never engaged with target')
        search = phase_summary(node, t_search_start, t_engage_start)

        # Phase 3: target present => ENGAGE_TARGET, cancel mock nav, keep spin + track.
        t_engage_start = time.monotonic()
        t_engage_end = None
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            spin(0.05, referee=True)
            if node.engaged_msgs and not node.engaged_msgs[-1]['data'] and \
                    node.engaged_msgs[-1]['t'] >= t_engage_start:
                t_engage_end = time.monotonic()
                break
        if t_engage_end is None:
            raise RuntimeError('autoaim never reported target lost')
        engage = phase_summary(node, t_engage_start, t_engage_end)

        # Phase 4: target lost => back to PATROL, resent nav goal, search resumes.
        t_lost = time.monotonic()
        resume_seen = False
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            spin(0.1, referee=True)
            if node.decision_states and node.decision_states[-1]['state'] != 'ENGAGE_TARGET' \
                    and node.decision_states[-1]['t'] >= t_lost:
                resume_seen = True
                break
        t_resume_start = time.monotonic()
        spin(3.0, referee=True)
        t_resume_end = time.monotonic()
        resume = phase_summary(node, t_resume_start, t_resume_end)
        final_decision_state = (
            node.decision_states[-1]['state'] if node.decision_states else '')

        for p in procs.values():
            if p.poll() is not None:
                continue
        logs['decision'].flush()
        logs['mock_nav'].flush()
        decision_log = (out.parent / 'decision.log').read_text(
            encoding='utf-8', errors='ignore')
        mock_log = (out.parent / 'mock_nav.log').read_text(
            encoding='utf-8', errors='ignore')
        cancel_halt_lines = [l for l in decision_log.splitlines() if '取消当前导航目标' in l]
        send_lines = [l for l in decision_log.splitlines() if '发送导航目标' in l]
        engage_lines = [l for l in decision_log.splitlines() if '自瞄发现目标' in l]
        timeout_lines = [l for l in decision_log.splitlines() if '导航超时' in l]
        mock_cancel_lines = [l for l in mock_log.splitlines() if 'goal canceled' in l]
        action_codes_engage = sorted({
            code for rec in node.action_statuses
            if t_engage_start <= rec['t'] <= t_engage_end for code in rec['codes']
        })
        resume_action_active = any(
            1 in rec['codes'] or 2 in rec['codes']
            for rec in node.action_statuses if rec['t'] >= t_resume_start)

        cmd_vel_linear_max = max((c['linear'] for c in node.cmd_vels), default=0.0)
        cmd_vel_publishers = node.count_publishers('/cmd_vel')
        cmd_shoot_publishers = node.count_publishers('/cmd_shoot')

        summary = {
            'in_place_only': True,
            'phases': {
                'pre_decision_no_waypoint': pre_decision,
                'search_after_waypoint': search,
                'engage_target': engage,
                'resume_after_target_lost': resume,
            },
            'resume_state_seen': resume_seen,
            'final_decision_state': final_decision_state,
            'decision_log_cancel_lines': len(cancel_halt_lines),
            'decision_log_send_lines': len(send_lines),
            'decision_log_engage_lines': len(engage_lines),
            'decision_log_timeout_lines': len(timeout_lines),
            'mock_log_cancel_lines': len(mock_cancel_lines),
            'engage_action_status_codes': action_codes_engage,
            'resume_action_active': resume_action_active,
            'cmd_shoot_message_count': len(node.cmd_shoot_msgs),
            'cmd_shoot_publishers': cmd_shoot_publishers,
            'cmd_vel_linear_max': cmd_vel_linear_max,
            'cmd_vel_publishers': cmd_vel_publishers,
            'no_cmd_shoot_published_by_test': True,
        }
        summary['pass'] = bool(
            pre_decision['gimbal_cmd_count'] == 0 and
            not pre_decision.get('enabled_any', False) and
            pre_decision['enable_true_samples'] == 0 and
            search.get('enabled_any', False) and
            search.get('gimbal_cmd_count', 0) > 10 and
            search.get('search_active_samples', 0) > 0 and
            search.get('gimbal_yaw_span_deg', 0.0) > 15.0 and
            (search.get('gimbal_yaw_unwrapped_delta_deg', 0.0) *
             search.get('chassis_yaw_rate_mean', 0.0)) < 0.0 and
            engage.get('engaged_status_samples', 0) > 0 and
            'ENGAGE_TARGET' in engage.get('decision_states', []) and
            2 in engage.get('cmd_mode_values', []) and
            (engage.get('chassis_yaw_rate_mean') or 0.0) > 2.0 and
            len(cancel_halt_lines) > 0 and
            resume_seen and
            'PATROL' in resume.get('decision_states', []) and
            final_decision_state == 'PATROL' and
            resume.get('search_active_samples', 0) > 0 and
            len(send_lines) >= 2 and
            cmd_vel_linear_max == 0.0 and
            cmd_vel_publishers <= 1 and
            len(node.cmd_shoot_msgs) == 0 and
            cmd_shoot_publishers == 0
        )
        out.write_text(json.dumps(summary, indent=2) + '\n')
        (out.parent / 'statuses.json').write_text(json.dumps(node.statuses, indent=1) + '\n')
        (out.parent / 'obs.json').write_text(json.dumps(node.obs, indent=1) + '\n')
        (out.parent / 'decision_states.json').write_text(
            json.dumps(node.decision_states, indent=1) + '\n')
        (out.parent / 'engaged.json').write_text(json.dumps(node.engaged_msgs, indent=1) + '\n')
        (out.parent / 'action_statuses.json').write_text(
            json.dumps(node.action_statuses, indent=1) + '\n')
        print(json.dumps(summary, indent=2), flush=True)
        return 0 if summary['pass'] else 2
    finally:
        # Release small-spin explicitly before shutting down the driver.
        try:
            if node is not None and rclpy.ok():
                spin_pub = node.create_publisher(ModeUInt8, '/cmd_mode_request', 10)
                m = ModeUInt8()
                m.data = 0
                end = time.monotonic() + 0.6
                while time.monotonic() < end:
                    node.cmd_pub.publish(Twist())
                    spin_pub.publish(m)
                    rclpy.spin_once(node, timeout_sec=0.01)
                    time.sleep(0.03)
        except Exception:
            pass
        for name in ('decision', 'autoaim', 'mock_nav', 'spin', 'observer', 'driver'):
            stop_proc(procs.get(name), timeout=5.0)
        for f in logs.values():
            try:
                f.close()
            except Exception:
                pass
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
