#!/usr/bin/env python3
"""Run the livef (spin_nav) and slam_spin fault-boundary cases and aggregate rows."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
DEFAULT_BAG = ('/home/whiper/ros_ws/pb2025_loopback_ws/diagnostics/'
               'jetson_static_20261209_214830/bag/bag_0.db3')
DEFAULT_LIO = ('/home/whiper/ros_ws/pb2025_loopback_ws/diagnostics/'
               'live_20261212/replay/install/point_lio/lib/point_lio/pointlio_mapping')

LIVEF = '--spin-rate 3 --gimbal-gain 7 --gimbal-max-rate 8 --live-joint --alpha .3'


def livef_cases():
    return [
        ('livef_base_parallel', 'parallel', LIVEF),
        ('livef_stall300_parallel', 'parallel', LIVEF + ' --stall-ms 300 --stall-at 4.0'),
        ('livef_stall300_obstacle', 'obstacle', LIVEF + ' --stall-ms 300 --stall-at 4.0'),
        ('livef_wheel_yaw_parallel', 'parallel', LIVEF + ' --wheel-yaw-drift-per-m 0.12'),
        ('livef_wheel_scale_parallel', 'parallel', LIVEF + ' --wheel-scale 1.3'),
        ('livef_gimbal8_outer', 'outer', LIVEF),
        ('livef_gimbal3_outer', 'outer', LIVEF.replace('--gimbal-max-rate 8', '--gimbal-max-rate 3')),
        ('livef_gimbal08_outer', 'outer', LIVEF.replace('--gimbal-max-rate 8', '--gimbal-max-rate 0.8')),
        ('livef_off_base_parallel', 'parallel', LIVEF + ' --profile off'),
        ('livef_off_wheel_yaw_parallel', 'parallel',
         LIVEF + ' --profile off --wheel-yaw-drift-per-m 0.12'),
    ]


def slam_cases():
    base = '--frames 300 --spin-rate 3 --gimbal-max-rate 8'
    return [
        ('slam_base_low', 'low', base),
        ('slam_gap300_low', 'low', base + ' --pose-gap-ms 300 --pose-gap-at 2.0'),
        ('slam_startup300_low', 'low', base + ' --startup-stale-ms 300'),
        ('slam_spin0_wheelbase', 'low', '--frames 300 --spin-rate 0 --gimbal-max-rate 8'),
        ('slam_spin0_wheel_drift', 'low',
         '--frames 300 --spin-rate 0 --gimbal-max-rate 8 --wheel-yaw-drift-per-m 0.12'),
        ('slam_outer_gimbal8', 'outer', base),
        ('slam_outer_gimbal3', 'outer', base.replace('--gimbal-max-rate 8', '--gimbal-max-rate 3')),
        ('slam_outer_gimbal08', 'outer', base.replace('--gimbal-max-rate 8', '--gimbal-max-rate 0.8')),
    ]


def run_all(args):
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out / 'roslog').mkdir()
    rows = []
    env0 = os.environ.copy()
    env0.update(ROS_LOCALHOST_ONLY='1', IGN_IP='127.0.0.1',
                IGN_GAZEBO_SYSTEM_PLUGIN_PATH=env0.get('WALL_BUILD', '/tmp/spin3-build'),
                OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
    for key in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                'FASTDDS_DEFAULT_PROFILES_FILE'):
        env0.pop(key, None)
    if args.groups == 'livef':
        cases = livef_cases()
    elif args.groups == 'slam':
        cases = slam_cases()
    else:
        cases = [('livef',) + x for x in livef_cases()] + [('slam',) + x for x in slam_cases()]
    for idx, case in enumerate(cases):
        if len(case) == 4:
            group, name, scene, flags = case
        else:
            group = 'livef' if args.groups == 'livef' else 'slam'
            name, scene, flags = case
        run_out = out / name
        env = env0.copy()
        env['IGN_PARTITION'] = 'p2_' + uuid.uuid4().hex
        if group == 'slam':
            env.update(ROS_DOMAIN_ID=str(190 + (idx % 10)),
                       RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                       ROS_LOG_DIR=str(out / 'roslog'))
            cmd = [sys.executable, str(HERE / 'slam_spin.py'), '--out', str(run_out),
                   '--scene', scene, '--bag', str(args.bag), '--lio', str(args.lio),
                   *flags.split()]
        else:
            env['ROS_LOG_DIR'] = str(out / 'roslog')
            cmd = [sys.executable, str(HERE / 'spin_nav.py'), scene, str(run_out),
                   *flags.split()]
        t0 = time.monotonic()
        print(f'[{idx+1}/{len(cases)}] {name} start', flush=True)
        try:
            with (out / (name + '.log')).open('w') as log:
                proc = subprocess.run(cmd, env=env, cwd=HERE, stdout=log,
                                      stderr=subprocess.STDOUT, timeout=180)
            data = json.loads((run_out / 'summary.json').read_text())
            if isinstance(data, list):
                for row in data:
                    if row.get('variant') in ('full', 'full_d0', 'full_d40', 'full_d80',
                                              'full_d40_pred', 'full_d80_pred'):
                        r = dict(row)
                        r['case'] = name
                        rows.append(r)
            else:
                r = dict(data)
                r['case'] = name
                rows.append(r)
            print(f'[{idx+1}/{len(cases)}] {name} done rc={proc.returncode} '
                  f'wall={time.monotonic()-t0:.1f}s', flush=True)
        except Exception as exc:
            rows.append(dict(case=name, error=str(exc)))
            print(f'[{idx+1}/{len(cases)}] {name} ERROR {exc}', flush=True)
        keys = []
        for r in rows:
            for k in r:
                if k not in keys:
                    keys.append(k)
        with (out / 'metrics.csv').open('w') as f:
            w = csv.DictWriter(f, fieldnames=keys, lineterminator='\n')
            w.writeheader()
            for r in rows:
                w.writerow({k: ('' if v is None else v) for k, v in r.items()})
        (out / 'summary.json').write_text(json.dumps(rows, indent=2, default=str) + '\n')
    return 0


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out', type=Path)
    ap.add_argument('--groups', choices=('livef', 'slam'), default='slam')
    ap.add_argument('--bag', type=Path, default=Path(DEFAULT_BAG))
    ap.add_argument('--lio', type=Path, default=Path(DEFAULT_LIO))
    raise SystemExit(run_all(ap.parse_args()))
