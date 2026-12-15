#!/usr/bin/env python3
"""Run the full-chain single-variable matrix and aggregate summary.json rows."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
DEFAULT_BAG = ('/home/whiper/ros_ws/pb2025_loopback_ws/diagnostics/'
               'jetson_static_20261209_214830/bag/bag_0.db3')


def common(goal_distance):
    return ['--filter', 'full', '--min-height', '-0.35',
            '--spin-rate', '3', '--max-total-wz', '3', '--gimbal-max-rate', '8',
            '--scan-noise-scale', '0', '--scan-stride', '16',
            '--slam-min-travel', '0', '--slam-min-heading', '0',
            '--goal-distance', str(goal_distance)]


def configs():
    rows = []
    # Phase 1 filter/min_height sweep on low_chain.
    for mode in ('raw', 'cylinder', 'ground', 'full'):
        a = common(2.8)
        a[a.index('full')] = mode
        rows.append(dict(name=f'p1_filter_{mode}', group='filter',
                         scene='low_chain', args=a, trial=22, timeout=21))
    a = common(2.8)
    a[a.index('-0.35')] = '0.02'
    rows.append(dict(name='p1_height_002', group='filter',
                     scene='low_chain', args=a, trial=22, timeout=21))
    # Phase 1 spin clamp sweep on obstacle detour scene.
    for wz in (1.5, 3.0):
        a = common(2.8)
        a[a.index('--max-total-wz') + 1] = str(wz)
        rows.append(dict(name=f'p1_maxwz_{str(wz).replace(".", "")}',
                         group='spin', scene='chain_obstacle', args=a,
                         trial=22, timeout=21))
    # Phase 1 gimbal relative-rate sweep on right-turn scene.
    for rate in (8, 3, 0.8):
        a = common(2.65)
        a[a.index('8')] = str(rate)
        rows.append(dict(name=f'p1_gimbal_{str(rate).replace(".", "")}',
                         group='gimbal', scene='chain_outer', args=a,
                         trial=22, timeout=21))
    # Phase 2 fault injections on the full chain.
    a = common(2.8) + ['--startup-stale-ms', '300']
    rows.append(dict(name='p2_startup_stale_300', group='fault_delay',
                     scene='low_chain', args=a, trial=22, timeout=21))
    a = common(2.8) + ['--stall-ms', '300', '--stall-at', '2.5', '--stall-scan']
    rows.append(dict(name='p2_dds_stall_300', group='fault_delay',
                     scene='low_chain', args=a, trial=22, timeout=21))
    for name, extra in (
            ('p2_wheel_base_spin0', []),
            ('p2_wheel_yaw_feedback_26', ['--wheel-feedback-yaw-scale', '2.6']),
            ('p2_wheel_yaw_drift', ['--wheel-yaw-drift-per-m', '0.12']),
            ('p2_wheel_scale_130', ['--wheel-scale', '1.3'])):
        a = common(2.8)
        a[a.index('3')] = '0'  # spin_rate
        a += extra
        rows.append(dict(name=name, group='fault_wheel', scene='low_chain',
                         args=a, trial=20, timeout=19))
    # Round-2 single-variable gate: only chassis_drive freshness_timeout changes.
    for name, extra, gate in (
            ('fresh_base_gate0', [], 0),
            ('fresh_base_gate125', [], 125),
            ('fresh_startup300_gate0', ['--startup-stale-ms', '300'], 0),
            ('fresh_startup300_gate125', ['--startup-stale-ms', '300'], 125),
            ('fresh_stall300_gate0',
             ['--stall-ms', '300', '--stall-at', '2.5', '--stall-scan'], 0),
            ('fresh_stall300_gate125',
             ['--stall-ms', '300', '--stall-at', '2.5', '--stall-scan'], 125)):
        a = common(2.8) + extra + ['--freshness-timeout-ms', str(gate)]
        rows.append(dict(name=name, group='freshness', scene='low_chain',
                         args=a, trial=22, timeout=21))
    # Continuous waypoint coverage under the same production chain.
    a = common(2.8) + ['--freshness-timeout-ms', '125']
    rows.append(dict(name='wp_single_low', group='waypoints', scene='low_chain',
                     args=a, trial=24, timeout=22))
    a = common(2.8) + ['--freshness-timeout-ms', '125',
                       '--waypoint-distances', '0.9,1.8,2.8']
    rows.append(dict(name='wp_multi_low', group='waypoints', scene='low_chain',
                     args=a, trial=28, timeout=26))
    a = common(2.65) + ['--freshness-timeout-ms', '125',
                        '--waypoint-distances', '0.8,1.6,2.65']
    rows.append(dict(name='wp_multi_outer', group='waypoints', scene='chain_outer',
                     args=a, trial=32, timeout=30))
    # Gimbal axis damping sweep under 3 rad/s spin on the right-turn scene.
    for kd in (0.35, 0.15, 0.1, 0.05, 0.0):
        a = common(2.65) + ['--freshness-timeout-ms', '125',
                            '--axis-kd', str(kd)]
        rows.append(dict(name=f'axis_kd_{str(kd).replace(".", "")}',
                         group='axis', scene='chain_outer', args=a,
                         trial=24, timeout=22))
    for kd in (0.35, 0.1, 0.05, 0.0):
        a = common(2.8) + ['--freshness-timeout-ms', '125',
                           '--axis-kd', str(kd)]
        rows.append(dict(name=f'axis_low_kd_{str(kd).replace(".", "")}',
                         group='axis', scene='low_chain', args=a,
                         trial=24, timeout=22))
    a = common(2.8) + ['--freshness-timeout-ms', '125', '--axis-kd', '0.15']
    rows.append(dict(name='axis_low_kd_015', group='axis', scene='low_chain',
                     args=a, trial=24, timeout=22))
    a = common(2.65) + ['--freshness-timeout-ms', '125', '--axis-kd', '0.15',
                        '--waypoint-distances', '0.8,1.6,2.65']
    rows.append(dict(name='wp_multi_outer_axis015', group='axis', scene='chain_outer',
                     args=a, trial=32, timeout=30))
    for scene, dist, label in (('chain_outer', 2.65, 'axis_damp_axis'),
                               ('low_chain', 2.8, 'axis_low_damp_axis')):
        a = common(dist) + ['--freshness-timeout-ms', '125',
                            '--axis-kd', '0.35',
                            '--axis-damping-source', 'axis']
        rows.append(dict(name=label, group='axis', scene=scene, args=a,
                         trial=24, timeout=22))
    for kd in (0.35, 0.0):
        a = common(2.8) + ['--freshness-timeout-ms', '125', '--axis-kd', str(kd),
                           '--waypoint-distances', '0.9,1.8,2.8']
        rows.append(dict(name=f'wp_multi_low_axis{str(kd).replace(".", "")}',
                         group='axis', scene='low_chain', args=a,
                         trial=28, timeout=26))
    # Gimbal relative-rate ceiling sweep for real-robot margin / aiming margin.
    for rate in (3.0, 4.0, 4.5, 5.0, 6.0, 8.0):
        a = common(2.65)
        a[a.index('--gimbal-max-rate') + 1] = str(rate)
        a += ['--freshness-timeout-ms', '125', '--axis-max-rate', '20']
        rows.append(dict(name=f'gimbal_lim_{str(rate).replace(".", "")}',
                         group='gimbal_limit', scene='chain_outer', args=a,
                         trial=24, timeout=22))
    # Projection angular resolution single-variable check for low obstacles.
    for name, inc in (('scanres_720', 0.00872665), ('scanres_1440', 0.004363325)):
        a = common(2.8) + ['--freshness-timeout-ms', '125',
                           '--scan-angle-increment', str(inc)]
        rows.append(dict(name=name, group='scan_res', scene='low_chain', args=a,
                         trial=24, timeout=22))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out', type=Path)
    ap.add_argument('--groups', default='filter,spin,gimbal,fault_delay,fault_wheel')
    ap.add_argument('--only', default='')
    ap.add_argument('--bag', type=Path, default=Path(DEFAULT_BAG))
    ap.add_argument('--domain-base', type=int, default=181)
    args = ap.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    groups = set(args.groups.split(','))
    only = set(filter(None, args.only.split(',')))
    selected = [c for c in configs() if c['group'] in groups
                and (not only or c['name'] in only)]
    results = []
    for idx, cfg in enumerate(selected):
        run_out = out / cfg['name']
        cmd = [sys.executable, str(HERE / 'full_chain_lab.py'), '--out', str(run_out),
               '--scene', cfg['scene'], *cfg['args'],
               '--max-trial-s', str(cfg['trial']),
               '--goal-timeout-s', str(cfg['timeout']),
               '--bag', str(args.bag)]
        env = os.environ.copy()
        env.update(ROS_DOMAIN_ID=str(args.domain_base + (idx % 8)),
                   IGN_PARTITION=f'fc_{cfg["name"]}',
                   ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
        log_path = out / (cfg['name'] + '.log')
        t0 = time.monotonic()
        print(f'[{idx+1}/{len(selected)}] {cfg["name"]} start', flush=True)
        try:
            with log_path.open('w') as log:
                proc = subprocess.run(cmd, env=env, cwd=HERE, stdout=log,
                                      stderr=subprocess.STDOUT, timeout=90)
            row = json.loads((run_out / 'summary.json').read_text()) if (run_out / 'summary.json').exists() else {}
            row.update(name=cfg['name'], group=cfg['group'], returncode=proc.returncode,
                       wall_s=round(time.monotonic() - t0, 2))
        except Exception as exc:
            row = dict(name=cfg['name'], group=cfg['group'], error=str(exc),
                       wall_s=round(time.monotonic() - t0, 2))
        results.append(row)
        print(f'[{idx+1}/{len(selected)}] {cfg["name"]} done '
              f'status={row.get("action_status")} pass={row.get("pass")} '
              f'wall={row.get("wall_s")} err={row.get("error", "")}', flush=True)
        with (out / 'metrics.csv').open('w') as f:
            keys = []
            for r in results:
                for k in r:
                    if k not in keys:
                        keys.append(k)
            writer = csv.DictWriter(f, fieldnames=keys, lineterminator='\n')
            writer.writeheader()
            for r in results:
                writer.writerow({k: ('' if v is None else v) for k, v in r.items()})
        (out / 'summary.json').write_text(json.dumps(results, indent=2, default=str) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
