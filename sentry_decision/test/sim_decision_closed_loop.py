#!/usr/bin/env python3
"""Run sentry_decision against the decision-layer mock Nav2 simulation.

Modes:
  * default: automated closed-loop scenario (PATROL -> LOW_HP -> PATROL ->
    CONTEST -> PATROL -> DEFEND -> PATROL -> GOAL_BLOCKED recovery), exits
    with status 0 on pass.
  * --manual: keep mock sim + sentry_decision running, print Groot2 connect
    info and ros2 topic pub commands, wait for Ctrl-C.

No real robot, serial device, or Nav2 stack is started by this script.
"""

import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time

import yaml

# Configure the isolated ROS domain before importing rclpy / mock_nav2_sim.
_pre = argparse.ArgumentParser(add_help=False)
_pre.add_argument('--domain-id', default=os.environ.get('SENTRY_SIM_DOMAIN_ID', '196'))
_known, _ = _pre.parse_known_args()
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = str(_known.domain_id)
os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
for _key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
             'ROS_DISCOVERY_SERVER', 'ROS_NAMESPACE'):
    os.environ.pop(_key, None)

HERE = Path(__file__).resolve().parent
PKG_ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import rclpy
from rclpy.executors import MultiThreadedExecutor

from mock_nav2_sim import MockNavSim, load_waypoints_csv


def default_decision_bin():
    env = os.environ.get('SENTRY_DECISION_BIN', '')
    if env:
        return Path(env)
    candidates = [
        Path('/tmp/sentry_ws/install/sentry_decision/lib/sentry_decision/sentry_decision_node'),
        PKG_ROOT.parent / 'install/sentry_decision/lib/sentry_decision/sentry_decision_node',
    ]
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    found = shutil.which('sentry_decision_node')
    if found:
        return Path(found)
    raise FileNotFoundError(
        'sentry_decision_node not found; pass --decision-bin or set SENTRY_DECISION_BIN')


def port_open(port, host='127.0.0.1'):
    try:
        with socket.create_connection((host, port), timeout=0.2):
            return True
    except OSError:
        return False


class ScenarioFailure(RuntimeError):
    pass


def load_regions(path):
    root = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    regions = []
    for item in root.get('regions', []):
        points = [(float(p['x']), float(p['y'])) for p in item['points']]
        if len(points) > 3:
            dx = points[0][0] - points[-1][0]
            dy = points[0][1] - points[-1][1]
            if dx * dx + dy * dy < 0.02 * 0.02:
                points.pop()
        regions.append((str(item['id']), points))
    return regions


def point_in_polygon(poly, x, y):
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def region_at(regions, x, y):
    for region_id, points in regions:
        if point_in_polygon(points, x, y):
            return region_id
    return ''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--decision-bin', default='')
    parser.add_argument(
        '--region-file',
        default='/home/whiper/maps/slam_20261219-151100/region.yaml')
    parser.add_argument(
        '--waypoint-file',
        default='/home/whiper/maps/slam_20261219-151100/sim_test.csv')
    parser.add_argument(
        '--map-yaml',
        default='/home/whiper/maps/slam_20261219-151100/map.yaml')
    parser.add_argument('--bt-xml', default=str(PKG_ROOT / 'behavior_trees/sentry_decision.xml'))
    parser.add_argument(
        '--nav-spin-script',
        default=os.environ.get(
            'NAV_SPIN_REQUEST_SCRIPT',
            str(PKG_ROOT.parent / 'tools/nav_spin_request.py')))
    parser.add_argument('--domain-id', default=os.environ.get('SENTRY_SIM_DOMAIN_ID', '196'))
    parser.add_argument('--groot-port', type=int, default=5555)
    parser.add_argument('--speed', type=float, default=4.0)
    parser.add_argument('--default-wait-sec', type=float, default=0.3)
    parser.add_argument('--out', default='')
    parser.add_argument('--manual', action='store_true')
    parser.add_argument('--manual-duration', type=float, default=0.0,
                        help='optional auto-exit after N seconds in manual mode')
    args = parser.parse_args()

    decision_bin = Path(args.decision_bin) if args.decision_bin else default_decision_bin()
    if not decision_bin.is_file():
        print(f'ERROR: decision binary not found: {decision_bin}', file=sys.stderr)
        return 2

    if args.manual:
        return run_manual(args, decision_bin)
    return run_automated(args, decision_bin)


def build_decision_command(args, decision_bin):
    cmd = [
        str(decision_bin), '--ros-args', '-r', '__node:=sentry_decision',
        '-p', f'region_file:={args.region_file}',
        '-p', f'waypoint_file:={args.waypoint_file}',
        '-p', f'bt_xml:={args.bt_xml}',
        '-p', f'default_wait_sec:={args.default_wait_sec:.3f}',
        '-p', f'groot_port:={args.groot_port}',
        '-p', 'referee_topic:=/referee_state',
        '-p', 'goal_blocked_topic:=/goal_blocked',
        '-p', 'robot_base_frame:=base_footprint',
        '-p', 'map_frame:=map',
        '-p', 'tick_hz:=20.0',
    ]
    return cmd


def decision_env(decision_bin):
    env = os.environ.copy()
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    extra_libs = [
        Path('/tmp/btcpp4_install/lib'),
        Path('/tmp/sentry_ws/install/sentry_decision_msgs/lib'),
    ]
    existing = env.get('LD_LIBRARY_PATH', '')
    prefix = ':'.join(str(p) for p in extra_libs if p.is_dir())
    env['LD_LIBRARY_PATH'] = f'{prefix}:{existing}' if prefix and existing else (prefix or existing)
    return env


def stop_proc(proc):
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=2.0)


def start_runtime(args, decision_bin, out_dir, auto_referee, auto_goal_blocked):
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = out_dir / 'decision.log'
    log_file = open(log_path, 'w', encoding='utf-8')
    spin_log_path = out_dir / 'nav_spin_request.log'
    spin_log_file = open(spin_log_path, 'w', encoding='utf-8')

    spin_script = Path(args.nav_spin_script)
    if not spin_script.is_file():
        log_file.close()
        spin_log_file.close()
        raise ScenarioFailure(f'nav_spin_request script not found: {spin_script}')

    rclpy.init(args=[])
    sim = MockNavSim(
        args.map_yaml, args.waypoint_file,
        speed=args.speed, auto_referee=auto_referee,
        auto_goal_blocked=auto_goal_blocked)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(sim)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    time.sleep(0.5)

    spin_cmd = [
        sys.executable, str(spin_script),
        '--mode', '2', '--rate-hz', '10.0', '--release-sec', '0.6',
        '--mode-topic', '/spin_mode_request', '--override-timeout', '1.0',
    ]
    print('[sim] launching:', ' '.join(spin_cmd), flush=True)
    spin_child = subprocess.Popen(
        spin_cmd, stdout=spin_log_file, stderr=subprocess.STDOUT,
        env=decision_env(decision_bin), start_new_session=True)

    cmd = build_decision_command(args, decision_bin)
    print('[sim] launching:', ' '.join(cmd), flush=True)
    child = subprocess.Popen(
        cmd, stdout=log_file, stderr=subprocess.STDOUT,
        env=decision_env(decision_bin), start_new_session=True)

    deadline = time.monotonic() + 15.0
    ports_ready = False
    try:
        while time.monotonic() < deadline:
            if spin_child.poll() is not None:
                spin_log_file.flush()
                tail = spin_log_path.read_text(errors='replace')[-2000:]
                raise ScenarioFailure(
                    f'nav_spin_request exited early (code {spin_child.returncode})\n{tail}')
            if child.poll() is not None:
                log_file.flush()
                tail = log_path.read_text(errors='replace')[-4000:]
                raise ScenarioFailure(
                    f'sentry_decision exited early (code {child.returncode})\n{tail}')
            if args.groot_port > 0 and port_open(args.groot_port) and port_open(args.groot_port + 1):
                ports_ready = True
                break
            time.sleep(0.1)
        if args.groot_port > 0 and not ports_ready:
            raise ScenarioFailure(
                f'Groot2Publisher ports {args.groot_port}/{args.groot_port + 1} not listening')

        # Wait until the decision node publishes at least one state and TF region.
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            snap = sim.snapshot()
            if snap['decision_state'] != 'UNKNOWN' and snap['current_region'] != 'UNKNOWN':
                break
            time.sleep(0.05)
        else:
            raise ScenarioFailure('decision topics / TF region did not become ready')
    except Exception:
        stop_proc(child)
        stop_proc(spin_child)
        log_file.close()
        spin_log_file.close()
        executor.shutdown()
        if spin_thread.is_alive():
            spin_thread.join(timeout=2.0)
        sim.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        raise

    return dict(sim=sim, executor=executor, spin_thread=spin_thread,
                child=child, log_file=log_file, log_path=log_path,
                spin_child=spin_child, spin_log_file=spin_log_file,
                spin_log_path=spin_log_path, ports_ready=ports_ready)


def stop_runtime(runtime):
    if runtime is None:
        return
    stop_proc(runtime.get('child'))
    stop_proc(runtime.get('spin_child'))
    log_file = runtime.get('log_file')
    if log_file is not None:
        log_file.close()
    spin_log_file = runtime.get('spin_log_file')
    if spin_log_file is not None:
        spin_log_file.close()
    executor = runtime.get('executor')
    sim = runtime.get('sim')
    if executor is not None:
        executor.shutdown()
    spin_thread = runtime.get('spin_thread')
    if spin_thread is not None and spin_thread.is_alive():
        spin_thread.join(timeout=2.0)
    if sim is not None:
        sim.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def print_manual_help(args, out_dir):
    dom = args.domain_id
    print('\n================ 手动裁判系统仿真 ================', flush=True)
    print(f'decision log: {out_dir / "decision.log"}', flush=True)
    print(f'Groot2 端口: server={args.groot_port}, publisher={args.groot_port + 1}', flush=True)
    print('1) 打开 Groot2（/home/whiper/Groot2/groot2.sh），Monitor 连接 127.0.0.1:%d' %
          args.groot_port, flush=True)
    print('   或 Editor 打开:', PKG_ROOT / 'behavior_trees/sentry_decision.btproj', flush=True)
    print('2) 新开终端发布裁判系统状态（用 -r 保持刷新，停止后 3 s 进入 WAIT_REFEREE）:', flush=True)
    source = (
        'source /opt/ros/humble/setup.bash && '
        'source /tmp/sentry_ws/install/local_setup.bash && '
        f'export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID={dom} '
        'RMW_IMPLEMENTATION=rmw_fastrtps_cpp'
    )
    print(f'   {source}', flush=True)
    print('   # 正常巡逻:', flush=True)
    print('   ros2 topic pub -r 2 /referee_state sentry_decision_msgs/msg/RefereeState '
          '"{hp: 400.0, zone_status: true, is_defence: false, is_attack: false}"', flush=True)
    print('   # 低血量回家: hp: 120.0; 血量恢复到 350 以上自动离开', flush=True)
    print('   # 区域未占领: zone_status: false → 去 gain_region', flush=True)
    print('   # 防守: is_defence: true → 去 defend_region', flush=True)
    print('   # 到达 gain_region 后小陀螺会自动请求 8 rad/s，离开前先降到 3 rad/s', flush=True)
    print('   # 可观察: ros2 topic echo /spin_mode_request 与 /chassis_observation', flush=True)
    print('   # 手动阻塞导航:', flush=True)
    print('   ros2 topic pub --once /goal_blocked std_msgs/msg/Bool "{data: true}"', flush=True)
    print('   ros2 topic pub --once /goal_blocked std_msgs/msg/Bool "{data: false}"', flush=True)
    print('也可以另开终端执行 ros2 topic echo /decision/state 与 '
          'ros2 topic echo /decision/current_region', flush=True)
    print('Ctrl-C 结束仿真。', flush=True)
    print('=================================================\n', flush=True)


def run_manual(args, decision_bin):
    out_dir = Path(args.out) if args.out else Path('/tmp/sentry_decision_manual')
    runtime = None
    try:
        runtime = start_runtime(
            args, decision_bin, out_dir,
            auto_referee=False, auto_goal_blocked=False)
        print_manual_help(args, out_dir)
        deadline = (time.monotonic() + args.manual_duration) if args.manual_duration > 0 else None
        while True:
            if runtime['child'].poll() is not None:
                raise ScenarioFailure(
                    f'sentry_decision exited (code {runtime["child"].returncode})')
            if deadline is not None and time.monotonic() >= deadline:
                break
            time.sleep(0.2)
        return 0
    except KeyboardInterrupt:
        print('\n[sim] interrupted, shutting down', flush=True)
        return 0
    except Exception as exc:
        print(f'[sim] ERROR: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        stop_runtime(runtime)


def run_automated(args, decision_bin):
    out_dir = Path(args.out) if args.out else Path('/tmp/sentry_decision_sim')
    runtime = None
    checks = []
    try:
        runtime = start_runtime(
            args, decision_bin, out_dir,
            auto_referee=True, auto_goal_blocked=True)
        sim = runtime['sim']

        def check(name, condition, detail=''):
            checks.append(dict(name=name, pass_=bool(condition), detail=detail))
            if not condition:
                raise ScenarioFailure(f'{name} failed: {detail}')
            print(f'[PASS] {name} {detail}', flush=True)

        def wait_for(predicate, timeout, desc):
            deadline = time.monotonic() + timeout
            last = None
            while time.monotonic() < deadline:
                last = predicate()
                if last:
                    return last
                time.sleep(0.05)
            raise ScenarioFailure(f'timeout waiting for {desc}; snapshot={sim.snapshot()}')

        def wait_state(state, timeout=8.0):
            wait_for(lambda: sim.snapshot()['decision_state'] == state, timeout,
                     f'decision state {state}')

        def wait_region(region, timeout=10.0):
            wait_for(lambda: sim.snapshot()['current_region'] == region, timeout,
                     f'current region {region}')

        def wait_goal_count(count, timeout=10.0):
            wait_for(lambda: sim.snapshot()['goals_count'] >= count, timeout,
                     f'at least {count} navigation goals')

        def wait_new_goal(before_count, predicate=None, timeout=6.0):
            def check():
                goals = sim.goals()
                if len(goals) <= before_count:
                    return None
                for goal in goals[before_count:]:
                    if predicate is None or predicate(goal):
                        return goal
                return None
            return wait_for(check, timeout,
                            f'new navigation goal after #{before_count}')

        def wait_goal_status(goal_id, status, timeout=10.0):
            wait_for(lambda: next((g for g in sim.goals()
                                   if g['id'] == goal_id and g['status'] == status), None),
                     timeout, f'goal #{goal_id} status={status}')

        def last_goal():
            goals = sim.goals()
            return goals[-1] if goals else None

        def near(goal, x, y, tol=0.35):
            return goal is not None and abs(goal['x'] - x) <= tol and abs(goal['y'] - y) <= tol

        # Resolve targets from the configured region.yaml and waypoint CSV.
        waypoints = load_waypoints_csv(args.waypoint_file)
        regions = load_regions(args.region_file)

        def find_region_waypoint(region_id):
            for wp in waypoints:
                if region_at(regions, wp['x'], wp['y']) == region_id:
                    return (wp['x'], wp['y'])
            raise ScenarioFailure(
                f'no waypoint inside region {region_id} in {args.waypoint_file}')

        home = find_region_waypoint('home_site')
        gain = find_region_waypoint('gain_region')
        defend = find_region_waypoint('defend_region')
        first_patrol = (waypoints[0]['x'], waypoints[0]['y'])
        first_region = region_at(regions, *first_patrol) or 'OUTSIDE'

        check('groot2_ports_listening', runtime['ports_ready'],
              f'ports {args.groot_port}/{args.groot_port + 1}')
        log_text = runtime['log_path'].read_text(errors='replace')
        check('groot2_publisher_logged',
              'Groot2Publisher 已启动' in log_text,
              'decision.log contains Groot2Publisher startup line')

        # Start with valid referee state: healthy, zone held -> patrol.
        sim.set_referee(400.0, True, False, False)
        wait_state('PATROL')
        wait_goal_count(1)
        first_goal = last_goal()
        check('patrol_first_goal', near(first_goal, *first_patrol),
              f'goal=({first_goal["x"]:.2f}, {first_goal["y"]:.2f})')
        wait_for(lambda: sim.goals()[0]['status'] == 'succeeded', 8.0,
                 'patrol first waypoint arrival')
        wait_goal_count(2)
        check('patrol_advances_to_next_waypoint', sim.snapshot()['goals_count'] >= 2,
              f'goals={sim.snapshot()["goals_count"]}')
        check('patrol_region_after_first_goal',
              sim.snapshot()['current_region'] == first_region,
              f'region={sim.snapshot()["current_region"]}, expected={first_region}')

        # Low HP while patrolling -> cancel patrol goal, retreat to home_site.
        goals_before_retreat = sim.snapshot()['goals_count']
        sim.set_referee(120.0, True, False, False)
        wait_state('RETREAT_HOME')
        retreat_goal = wait_new_goal(
            goals_before_retreat, lambda g: near(g, *home), 5.0)
        wait_region('home_site', 10.0)
        wait_goal_status(retreat_goal['id'], 'succeeded', 8.0)
        goals_hold = sim.snapshot()['goals_count']
        time.sleep(0.8)
        check('low_hp_hold_at_home', sim.snapshot()['goals_count'] == goals_hold,
              f'goals={sim.snapshot()["goals_count"]}, state={sim.snapshot()["decision_state"]}')
        check('low_hp_state_stable',
              sim.snapshot()['decision_state'] == 'RETREAT_HOME',
              f'state={sim.snapshot()["decision_state"]}')

        # Recover -> patrol resumes and makes progress.
        goals_before_resume = sim.snapshot()['goals_count']
        sim.set_referee(400.0, True, False, False)
        wait_state('PATROL')
        resume_goal = wait_new_goal(goals_before_resume, timeout=5.0)
        check('patrol_resumes_after_recovery', True,
              f'new goal #{resume_goal["id"]}')

        # Lose centre zone while patrolling -> contest gain_region.
        goals_before_contest = sim.snapshot()['goals_count']
        sim.set_referee(400.0, False, False, False)
        wait_state('CONTEST_GAIN')
        contest_goal = wait_new_goal(
            goals_before_contest, lambda g: near(g, *gain), 5.0)
        wait_region('gain_region', 10.0)
        wait_goal_status(contest_goal['id'], 'succeeded', 8.0)
        wait_for(lambda: sim.snapshot()['spin_mode'] == 4, 3.0,
                 'tracking mode 4 request after gain arrival')
        wait_for(lambda: sim.snapshot()['spin_rate'] >= 7.9, 4.0,
                 'spin ramp to 8 rad/s')
        high_rate = sim.snapshot()['spin_rate']
        check('gain_arrival_spin_up',
              high_rate >= 7.9 and sim.snapshot()['decision_state'] == 'CONTEST_GAIN',
              f'spin={high_rate:.2f} rad/s, state={sim.snapshot()["decision_state"]}')
        goals_hold = sim.snapshot()['goals_count']
        time.sleep(0.5)
        check('contest_hold_in_gain_region',
              sim.snapshot()['goals_count'] == goals_hold and
              sim.snapshot()['decision_state'] == 'CONTEST_GAIN',
              f'goals={sim.snapshot()["goals_count"]}, state={sim.snapshot()["decision_state"]}')

        # Capture zone -> patrol again; next goal must wait for spin-down to 3 rad/s.
        goals_before_release = sim.snapshot()['goals_count']
        sim.set_referee(400.0, True, False, False)
        wait_state('PATROL')
        release_goal = wait_new_goal(goals_before_release, timeout=6.0)
        check('gain_departure_spin_down_before_next_goal',
              release_goal['spin_rate_at_start'] <= 3.6 and
              release_goal['spin_mode_at_start'] == 2,
              f"goal#{release_goal['id']} spin={release_goal['spin_rate_at_start']:.2f} "
              f"mode={release_goal['spin_mode_at_start']}")

        # Defence posture -> defend_region and hold.
        goals_before_defence = sim.snapshot()['goals_count']
        sim.set_referee(400.0, True, True, False)
        wait_state('DEFEND_REGION')
        defence_goal = wait_new_goal(
            goals_before_defence, lambda g: near(g, *defend), 5.0)
        wait_region('defend_region', 10.0)
        wait_goal_status(defence_goal['id'], 'succeeded', 8.0)
        goals_hold = sim.snapshot()['goals_count']
        time.sleep(0.5)
        check('defend_hold_in_defend_region',
              sim.snapshot()['goals_count'] == goals_hold and
              sim.snapshot()['decision_state'] == 'DEFEND_REGION',
              f'goals={sim.snapshot()["goals_count"]}, state={sim.snapshot()["decision_state"]}')

        # End defence -> patrol again, then block the active goal and verify hold.
        goals_before_patrol = sim.snapshot()['goals_count']
        sim.set_referee(400.0, True, False, False)
        wait_state('PATROL')
        patrol_goal = wait_new_goal(goals_before_patrol, timeout=5.0)
        time.sleep(0.25)
        active_before = patrol_goal
        sim.set_goal_blocked(True)
        wait_for(lambda: sim.snapshot()['decision_blocked'], 3.0,
                 '/decision/goal_blocked=true')
        goals_hold = sim.snapshot()['goals_count']
        time.sleep(1.2)
        snap = sim.snapshot()
        check('goal_blocked_holds_without_cancel',
              snap['goals_count'] == goals_hold and
              snap['decision_state'] == 'PATROL' and
              last_goal()['id'] == active_before['id'],
              f'goals={snap["goals_count"]}, state={snap["decision_state"]}')
        sim.set_goal_blocked(False)
        wait_for(lambda: not sim.snapshot()['decision_blocked'], 3.0,
                 '/decision/goal_blocked=false')
        wait_goal_status(active_before['id'], 'succeeded', 10.0)
        wait_goal_count(active_before['id'] + 1, 5.0)
        check('goal_blocked_resumes_to_arrival',
              sim.snapshot()['decision_state'] == 'PATROL',
              f'goal={active_before["id"]} status=succeeded, next goal sent')

        # Stop referee messages -> stale protection cancels navigation and holds.
        sim.pause_referee(True)
        wait_state('WAIT_REFEREE', 6.0)
        goals_hold = sim.snapshot()['goals_count']
        time.sleep(0.8)
        check('referee_stale_holds_without_goals',
              sim.snapshot()['goals_count'] == goals_hold and
              sim.snapshot()['decision_state'] == 'WAIT_REFEREE',
              f'goals={sim.snapshot()["goals_count"]}, state={sim.snapshot()["decision_state"]}')
        sim.pause_referee(False)
        wait_state('PATROL', 5.0)
        wait_new_goal(goals_hold, timeout=5.0)
        check('referee_stale_recovers_to_patrol', True,
              f'state={sim.snapshot()["decision_state"]}')

        summary = dict(
            pass_=True,
            domain_id=args.domain_id,
            groot_port=args.groot_port,
            log=str(runtime['log_path']),
            goals=sim.goals(),
            checks=checks,
        )
        write_summary(args, summary, out_dir)
        print('\n=== 决策层仿真闭环测试 PASS ===', flush=True)
        print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
        return 0
    except Exception as exc:
        summary = dict(pass_=False, error=str(exc), checks=checks)
        write_summary(args, summary, out_dir)
        print(f'\n=== 决策层仿真闭环测试 FAIL: {exc} ===', file=sys.stderr, flush=True)
        if runtime is not None:
            try:
                tail = runtime['log_path'].read_text(errors='replace')[-5000:]
                print('--- decision.log tail ---\n' + tail, file=sys.stderr, flush=True)
            except Exception:
                pass
        return 1
    finally:
        stop_runtime(runtime)


def write_summary(args, summary, out_dir):
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / 'summary.json'
    path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    sys.exit(main())
