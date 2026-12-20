#!/usr/bin/env python3
"""Run isolated full_chain_lab speed-policy cases and summarize metrics.

Inherit the built ROS/Gazebo environment from the caller:
  source /opt/ros/humble/setup.bash
  source <ws_livox>/install/local_setup.bash
  source <speed-ros-install>/local_setup.bash
  export WALL_BUILD=<native build dir>
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
BAG = Path('/home/whiper/ros_ws/pb2025_loopback_ws/diagnostics/'
           'jetson_static_20261209_214830/bag/bag_0.db3')

SCENARIOS = {
    'open': dict(scene='open', map='open_map.yaml', goal=3.5, extra=[]),
    'corner': dict(scene='chain_outer', map='chain_outer_map.yaml', goal=2.4, extra=[]),
    'obstacle': dict(scene='chain_obstacle', map='chain_obstacle_map.yaml',
                     goal=2.4, extra=[]),
    'dyn_cross': dict(scene='open', map='open_map.yaml', goal=3.5,
                      extra=['--dynamic-scenario', 'crossing',
                             '--dynamic-speed', '0.5', '--dynamic-start', '0.0']),
    'dyn_headon': dict(scene='open', map='open_map.yaml', goal=3.5,
                       extra=['--dynamic-scenario', 'headon',
                              '--dynamic-speed', '0.5', '--dynamic-start', '0.0']),
    'dyn_stop': dict(scene='open', map='open_map.yaml', goal=3.5,
                     extra=['--dynamic-scenario', 'stop',
                            '--dynamic-speed', '0.5', '--dynamic-start', '0.0']),
    'open_trap': dict(scene='open_trap', map='open_map.yaml', goal=3.5, extra=[]),
}

DEFAULT_ARGS = [
    '--nav-profile', 'release', '--use-speed-limiter',
    '--max-trial-s', '25', '--goal-timeout-s', '22',
    '--filter', 'full', '--min-height', '0.05',
    '--spin-rate', '3', '--max-total-wz', '3', '--gimbal-max-rate', '8',
    '--scan-noise-scale', '0', '--scan-stride', '16',
    '--slam-min-travel', '0', '--slam-min-heading', '0', '--seed', '42',
    '--bag', str(BAG),
]


def speed_jump_metrics(trace_file):
    """Adjacent sample differences, including startup and stop, P95 rounded down."""
    with trace_file.open(newline='') as stream:
        values = [float(r['cmd_lim_speed']) for r in csv.DictReader(stream)]
    jumps = sorted(abs(b - a) for a, b in zip(values, values[1:]))
    return {
        'cmd_lim_samples': len(values),
        'cmd_lim_jump_p95_mps': jumps[95 * (len(jumps) - 1) // 100] if jumps else None,
        'cmd_lim_jump_max_mps': jumps[-1] if jumps else None,
        'cmd_lim_jumps_gt_0p1': sum(d > .1 for d in jumps),
    }


def run_case(case, base_out, base_domain, timeout):
    idx = case['index']
    scenario = SCENARIOS[case['scenario']]
    out = Path(base_out) / case['name']
    if out.exists():
        import shutil
        shutil.rmtree(out)
    env = os.environ.copy()
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['ROS_DOMAIN_ID'] = str(base_domain + idx % 20)
    env['IGN_IP'] = '127.0.0.1'
    env['IGN_PARTITION'] = f"speed_{case['name']}_{idx}"
    env.setdefault('PYTHONDONTWRITEBYTECODE', '1')
    args = [
        sys.executable, '-u', str(HERE / 'full_chain_lab.py'),
        '--out', str(out), '--scene', scenario['scene'],
        '--localization-map', str(HERE / scenario['map']),
        '--linear-limit', str(case.get('linear_limit', 2.0)),
        '--goal-distance', str(scenario['goal']),
        *DEFAULT_ARGS, *scenario['extra'], *case.get('args', []),
    ]
    console = Path(base_out) / f"{case['name']}.console"
    start = time.monotonic()
    with console.open('w') as stream:
        proc = subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT,
                                cwd=HERE, env=env, start_new_session=True)
        try:
            proc.wait(timeout=timeout)
            rc = proc.returncode
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
            rc = -9
    summary_path = out / 'summary.json'
    if summary_path.is_file():
        summary = json.loads(summary_path.read_text())
    else:
        summary = {}
    keys = ('pass', 'dynamic_ok', 'action_status', 'action_result_s',
            'goal_error_final_m', 'settled', 'detour_ratio',
            'speed_actual_max', 'cmd_vel_max', 'min_clearance_m',
            'min_dynamic_clearance_m', 'dynamic_collisions', 'duration_s',
            'waypoints_total', 'waypoints_succeeded', 'waypoint_leg_s',
            'odom_max_gap_ms', 'odom_age_max_ms', 'scan_age_max_ms')
    result = {k: summary.get(k) for k in keys}
    if summary and (out / 'trace.csv').is_file():
        result.update(speed_jump_metrics(out / 'trace.csv'))
    result.update(case=case['name'], scenario=case['scenario'], rc=rc,
                  wall_s=round(time.monotonic() - start, 2),
                  used_args=case.get('args', []),
                  linear_limit=case.get('linear_limit', 2.0))
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('spec', type=Path, help='JSON list of case dicts')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--parallel', type=int, default=3)
    ap.add_argument('--base-domain', type=int, default=206)
    ap.add_argument('--timeout', type=float, default=90.0)
    args = ap.parse_args()
    cases = json.loads(args.spec.read_text())
    for i, case in enumerate(cases):
        case['index'] = i
    args.out.mkdir(parents=True, exist_ok=True)
    results = []
    with ThreadPoolExecutor(max_workers=args.parallel) as pool:
        futures = [pool.submit(run_case, c, args.out, args.base_domain, args.timeout)
                   for c in cases]
        for future in as_completed(futures):
            result = future.result()
            results.append(result)
            print(json.dumps(result, ensure_ascii=False), flush=True)
    results.sort(key=lambda r: r['case'])
    (args.out / 'results.json').write_text(
        json.dumps(results, indent=2, ensure_ascii=False) + '\n')


if __name__ == '__main__':
    main()
