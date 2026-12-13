"""One isolated, stamped Nav2 perturbation run. No robot launch or device IO."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation
from run import settings, stack, adapt, ARCHIVE, rclpy, ActionClient, NavigateToPose
from disturbance import Faults, SCENES, cases, clearance
from score import report
from disturbed_plant import DisturbedPlant
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from accept_test import Arrival, Monitor


def trial(n, client, monitor, goal, out, index, previous):
    n.first_plan = None
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.header.stamp = n.get_clock().now().to_msg()
    g.pose.pose.position.x, g.pose.pose.position.y = map(float, goal)
    g.pose.pose.orientation.w = 1.
    recoveries = []
    start = time.monotonic()
    send = client.send_goal_async(g, feedback_callback=lambda m: recoveries.append(
        m.feedback.number_of_recoveries))
    rclpy.spin_until_future_complete(n, send, timeout_sec=3.)
    handle = send.result()
    if handle is None or not handle.accepted:
        raise RuntimeError('goal not accepted')
    result = handle.get_result_async()
    gate = Arrival()
    status, result_at, passed_at = 0, None, None
    rows = []
    while True:
        rclpy.spin_once(n, timeout_sec=.003)
        now = time.monotonic()
        t = now-start
        if status == 0 and result.done():
            status, result_at = result.result().status, t
        elif rows and t < rows[-1]['t']+.009:
            continue
        sample = monitor.sample()
        odom = monitor.state['odometry'][1]
        age = (n.get_clock().now()-rclpy.time.Time.from_msg(odom.header.stamp)).nanoseconds*1e-6
        if sample:
            x, y, _, fb, cmd, w, cw = sample
            estimate = math.hypot(x-goal[0], y-goal[1])
            accepted = gate.update(now, status, estimate, fb, cmd, w < .02 and cw < 1e-6,
                                   stamp=monitor.stamp_ns)
        else:
            estimate = None
            accepted = gate.update(now, status, 0., 0., 0., False)
        if accepted and passed_at is None:
            passed_at = t
        v = n.commands['cmd_vel']
        rows.append(dict(t=t, x=n.pos[0], y=n.pos[1], yaw=n.pos[2],
                         v=np.linalg.norm(n.vel[:2]), w=abs(n.vel[2]),
                         raw=np.linalg.norm(n.commands['cmd_vel_raw'][:2]),
                         raw_x=n.commands['cmd_vel_raw'][0], raw_y=n.commands['cmd_vel_raw'][1],
                         cmd_x=v[0], cmd_y=v[1],
                         cmd=np.linalg.norm(v[:2]), cmd_w=abs(v[2]),
                         error=np.linalg.norm(n.pos[:2]-goal), observed_m=estimate,
                         age_ms=age, stale=int(not sample), accepted=int(accepted), status=status,
                         gap=clearance(n.pos, n.blocks), possible=n.stats[0], visible=n.stats[1],
                         **{k+'_ms': value for k, value in n.lags.items()}))
        if (t >= 18. or rows[-1]['gap'] <= 0 or
                (passed_at is not None and t-passed_at >= .5) or
                (result_at is not None and t-result_at > 4.)):
            break
    if not result.done():
        rclpy.spin_until_future_complete(n, handle.cancel_goal_async(), timeout_sec=1.)
    with (out/f'leg{index}.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    if n.first_plan is not None:
        np.savetxt(out/f'plan{index}.csv', n.first_plan, delimiter=',')
    m = report(rows, goal, n.first_plan, max(recoveries, default=0),
               start-previous if previous else None)
    m.update(goal=goal.tolist(), leg=index)
    return m, start+passed_at if passed_at else None


def run(args, faults):
    out = args.out.resolve()
    out.mkdir()
    model = out/'diagnostic.urdf'
    adapt(args.source, model)
    blocks, goals = SCENES[args.scene]
    record = dict(world_hold=args.world_hold, scene=args.scene, case=args.case, seed=args.seed, levels=vars(faults),
                  goals=goals, obstacles=blocks, results=[])
    with stack(out, .30, None, .70, domain=args.domain, faults=faults,
               world_hold=args.world_hold) as children:
        rclpy.init(args=[])
        n = DisturbedPlant(model, blocks, faults, args.seed)
        monitor = Monitor(n)
        client = ActionClient(n, NavigateToPose, 'navigate_to_pose')
        try:
            deadline = time.monotonic()+15.
            while time.monotonic()<deadline:
                rclpy.spin_once(n, timeout_sec=.01)
                if any(p.poll() is not None for p in children):
                    raise RuntimeError(f'child exited, see {out}')
                if (client.server_is_ready() and 'Managed nodes are active' in
                        (out/'manager.log').read_text() and n.count_publishers('cmd_vel')==1):
                    break
            else:
                raise RuntimeError('inactive navigation graph')
            tf = monitor.buf.lookup_transform('base_footprint', 'livox_physical', rclpy.time.Time())
            v, q = tf.transform.translation, tf.transform.rotation
            if not np.allclose([v.x, v.y, v.z], [0., .15, .42]):
                raise RuntimeError('unexpected physical mount')
            n.mount = (Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(), np.array([v.x,v.y,v.z]))
            record['active'] = settings(n)
            active = record['active']
            expected = {'chassis_drive.world_hold': args.world_hold,
                        'chassis_drive.mode': 'spin' if faults.spin else 'none',
                        'chassis_drive.max_linear_speed': .30,
                        'chassis_drive.linear_command_scale': .70,
                        'chassis_drive.max_total_wz': 1.5,
                        'controller_server.general_goal_checker.xy_goal_tolerance': .055}
            if faults.spin:
                expected['chassis_drive.spin_rate'] = faults.spin
            if any(active[key] != value for key, value in expected.items()):
                raise RuntimeError('runtime parameters do not match the requested trial')
            warm = time.monotonic()+.8+max(faults.cloud_ms, faults.tf_ms, faults.odom_ms)/1000
            while time.monotonic()<warm:
                rclpy.spin_once(n, timeout_sec=.01)
            if not n.count_subscribers('sim_cloud') or len(n.lags)!=3:
                raise RuntimeError('inactive sensor path')
            n.sequence = 0  # replay the same noise sequence from the first goal
            previous = None
            for i, goal in enumerate(goals):
                metric, previous = trial(n, client, monitor, np.array(goal), out, i, previous)
                record['results'].append(metric)
                (out/'metrics.json').write_text(json.dumps(record, indent=2, allow_nan=False)+'\n')
                print(args.scene, args.case, i, metric['failures'] or 'pass',
                      metric['result_m'], metric['final_m'], flush=True)
                if not metric['passed']:
                    break
            return int(not record['results'][-1]['passed'])
        finally:
            n.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--world-hold', action='store_true')
    ap.add_argument('--scene', choices=SCENES, required=True)
    ap.add_argument('--case', choices=cases(), default='base')
    ap.add_argument('--source', type=Path, default=ARCHIVE)
    ap.add_argument('--seed', type=int, default=20261213)
    ap.add_argument('--domain', type=int, choices=range(187, 200), default=187)
    for name in vars(Faults()):
        ap.add_argument('--'+name.replace('_','-'), type=float)
    args = ap.parse_args()
    levels = cases()[args.case]
    changes = {k: getattr(args,k) for k in vars(levels) if getattr(args,k) is not None}
    levels = Faults(**(vars(levels) | changes))
    if args.seed < 0 or any(not (0 <= x <= hi) for x, hi in zip(
            vars(levels).values(), (1.5, 500, 500, 500, 100, .5))):
        ap.error('invalid disturbance or seed')
    sys.exit(run(args, levels))
