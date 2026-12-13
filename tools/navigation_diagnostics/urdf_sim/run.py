"""Run axial and diagonal short goals on the isolated diagnostic plant."""
import argparse
import csv
import json
import math
import os
import subprocess
import sys
from pathlib import Path
import time

import numpy as np
from stack import stack, HERE
from model import adapt, ARCHIVE

os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='186',
                  RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from plant import Plant


class SlowObserver(Node):
    """Shadow the old accept_test callback budget without interfering with Nav2."""
    def __init__(self):
        super().__init__('legacy_monitor')
        self.odom = None
        self.scheduler = SingleThreadedExecutor()
        self.scheduler.add_node(self)
        be = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, 'odometry', lambda m: setattr(self, 'odom', m), be)
        self.create_subscription(Twist, 'cmd_vel', lambda m: None, be)
        self.create_subscription(Twist, 'serial/robot_motion', lambda m: None, be)
        self.create_subscription(JointState, 'serial/gimbal_joint_state', lambda m: None, 50)
        self.next = 0.

    def sample(self, target):
        if time.monotonic() >= self.next:
            self.scheduler.spin_once(timeout_sec=0.)
            self.next = time.monotonic()+.020
        if self.odom is None:
            return math.nan, math.nan
        p = self.odom.pose.pose.position
        age = self.get_clock().now() - rclpy.time.Time.from_msg(self.odom.header.stamp)
        return math.hypot(p.x-target[0], p.y-target[1]), age.nanoseconds*1e-9


def trial(n, client, direction, file, distance):
    origin = n.pos[:2].copy()
    unit = np.array(direction)/np.linalg.norm(direction)
    goal = origin + unit * distance
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.header.stamp = n.get_clock().now().to_msg()
    g.pose.pose.position.x, g.pose.pose.position.y = map(float, goal)
    g.pose.pose.orientation.w = 1.
    n.endpoint = None
    recoveries = []
    shadow = SlowObserver()
    send = client.send_goal_async(g, feedback_callback=lambda m: recoveries.append(
        m.feedback.number_of_recoveries))
    rclpy.spin_until_future_complete(n, send, timeout_sec=3.)
    handle = send.result()
    if not handle or not handle.accepted:
        raise RuntimeError('goal not accepted')
    future = handle.get_result_async()
    start = time.monotonic()
    result = None
    rows = []
    sample = 0.
    while time.monotonic()-start < 20:
        rclpy.spin_once(n, timeout_sec=.003)
        t = time.monotonic()-start
        legacy, age = shadow.sample(goal)
        if t < sample and (result is not None or not future.done()):
            continue
        sample = t+.009
        if result is None and future.done():
            result = len(rows)
        row = dict(t=t, x=n.pos[0], y=n.pos[1], error=np.linalg.norm(n.pos[:2]-goal),
                   along=(n.pos[:2]-goal) @ unit, legacy=legacy, age=age,
                   status=0 if result is None else future.result().status,
                   feedback=np.linalg.norm(n.vel[:2]))
        for name, v in n.commands.items():
            row[name] = np.linalg.norm(v[:2])
            row[name+'_x'], row[name+'_y'] = v[:2]
        rows.append(row)
        if result is not None and t-rows[result]['t'] > 1.6:
            break
    shadow.scheduler.shutdown()
    shadow.destroy_node()
    with file.open('w') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    if result is None:
        handle.cancel_goal_async()
        raise TimeoutError('no action result')
    event = rows[result]
    last_moving = max((r['t'] for r in rows if r['feedback'] >= .02), default=0.)
    last_cmd = max((r['t'] for r in rows if r['cmd_vel'] > 1e-6), default=0.)
    metrics = {k: max(r[k] for r in rows) for k in [*n.topics, 'feedback']}
    metrics.update(status=event['status'], result_s=event['t'], result_m=event['error'],
                   legacy_m=event['legacy'], legacy_age_s=event['age'],
                   cmd_end_s=last_cmd-event['t'], stop_s=last_moving-event['t'],
                   plan_error_m=np.linalg.norm(n.endpoint-goal) if n.endpoint is not None else None,
                   final_m=rows[-1]['error'], overshoot_m=max(0., max(r['along'] for r in rows)),
                   recoveries=max(recoveries, default=-1))
    metrics['pass'] = bool(metrics['status']==4 and metrics['recoveries']==0
                           and metrics['feedback']<=.300001 and metrics['final_m']<=.075
                           and metrics['overshoot_m']<=.02 and metrics['stop_s']<=.5
                           and metrics['cmd_end_s']<=.1 and metrics['plan_error_m'] is not None
                           and metrics['plan_error_m']<=.04 and metrics['cmd_vel_raw']>.1
                           and metrics['cmd_vel']<=.3 and metrics['result_m']<=.10
                           and all(r['error']<=.075 and r['feedback']<.02 and r['cmd_vel']<1e-6
                                   for r in rows if r['t']>rows[-1]['t']-1.))
    print(file.stem, json.dumps(metrics), flush=True)
    return metrics


def settings(n):
    actual = {}
    for node, names in {
        'controller_server': ['FollowPath.vx_max', 'FollowPath.vy_max',
                              'general_goal_checker.xy_goal_tolerance'],
        'velocity_smoother': ['max_velocity'],
        'fake_vel_transform': ['input_cmd_vel_topic', 'output_cmd_vel_topic'],
        'chassis_drive': ['max_linear_speed', 'linear_command_scale', 'mode', 'world_hold',
                          'spin_rate', 'max_total_wz'],
    }.items():
        client = n.create_client(GetParameters, node+'/get_parameters')
        if not client.wait_for_service(timeout_sec=2.):
            raise RuntimeError(node+' parameters unavailable')
        # A freshly discovered DDS service may lose the initial response.
        # Retry only the read, before any goal has been submitted.
        for _ in range(2):
            future = client.call_async(GetParameters.Request(names=names))
            rclpy.spin_until_future_complete(n, future, timeout_sec=2.)
            if future.done() and future.result() is not None:
                break
            future.cancel()
        else:
            raise RuntimeError(node+' parameter read timed out')
        for name, param in zip(names, future.result().values):
            value = {1: param.bool_value, 3: param.double_value, 4: param.string_value,
                     8: list(param.double_array_value)}[param.type]
            actual[node+'.'+name] = value
    return actual


def check_monitor(n, out):
    with (out/'monitor.log').open('w') as log:
        proc = subprocess.Popen([sys.executable, HERE.parent/'accept_test.py', '1.5', '1.0'],
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+24
            while proc.poll() is None and time.monotonic()<deadline:
                rclpy.spin_once(n, timeout_sec=.005)
            return proc.poll() == 0
        finally:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=3.)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--source', type=Path, default=ARCHIVE)
    ap.add_argument('--check-monitor', action='store_true')
    ap.add_argument('--limit', type=float, default=.30)
    ap.add_argument('--scale', type=float, default=.70)
    ap.add_argument('--tolerance', type=float)
    ap.add_argument('--gain', type=float, default=.97)
    ap.add_argument('--distance', type=float, default=1.5)
    ap.add_argument('--repeat', type=int, default=1)
    args = ap.parse_args()
    if not (0 < args.distance <= 1.5 and args.repeat >= 1 and 0 < args.gain <= 2):
        ap.error('invalid distance, repeat or gain')
    out = args.out.resolve()
    out.mkdir()
    model = out / 'diagnostic.urdf'
    adapt(args.source, model)
    with stack(out, args.limit, args.tolerance, args.scale) as children:
        rclpy.init(args=[])
        n = Plant(model, args.gain)
        buf = Buffer()
        listener = TransformListener(buf, n)
        client = ActionClient(n, NavigateToPose, 'navigate_to_pose')
        try:
            deadline = time.monotonic()+15
            while time.monotonic()<deadline:
                rclpy.spin_once(n, timeout_sec=.01)
                if any(p.poll() is not None for p in children):
                    raise RuntimeError(f'child exited, see {out}')
                if (client.server_is_ready() and 'Managed nodes are active' in
                        (out/'manager.log').read_text() and n.count_publishers('cmd_vel')==1):
                    break
            else:
                raise RuntimeError(f'graph inactive, see {out}')
            tf = buf.lookup_transform('base_footprint', 'livox_physical', rclpy.time.Time())
            v = tf.transform.translation
            if not np.allclose([v.x, v.y, v.z], [0., .15, .42]):
                raise ValueError(f'invalid mount {tf}')
            actual = settings(n)
            (out/'active.json').write_text(json.dumps(actual, indent=2)+'\n')
            if args.check_monitor and not check_monitor(n, out):
                raise RuntimeError(f'accept_test failed, see {out}/monitor.log')
            results = {}
            for i in range(args.repeat):
                for label, direction in [('axis', (0, 1)), ('diagonal', (1, 1))]:
                    key = f'{label}{i}'
                    sign = 1 if i%2 == 0 else -1
                    results[key] = trial(n, client, np.array(direction)*sign, out/(key+'.csv'),
                                         args.distance)
                    (out/'metrics.json').write_text(json.dumps(
                        dict(options=vars(args), results=results), default=str, indent=2)+'\n')
                    if results[key]['status'] != 4 or results[key]['recoveries']:
                        return 2
            return int(not all(r['pass'] for r in results.values()))
        finally:
            n.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
