"""Run a private Humble graph. No device driver or hardware launch file."""
import os
import signal
import subprocess
import sys
from contextlib import contextmanager
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def config(tolerance):
    bringup = ROOT / 'pb2025_nav_bringup'
    directory = bringup / 'config/reality'
    params = yaml.safe_load((directory / 'nav2_params.yaml').read_text().replace(
        '$(find-pkg-share pb2025_nav_bringup)', str(bringup)))
    for name, override in yaml.safe_load((directory / 'mppi_chassis.yaml').read_text()).items():
        params[name]['ros__parameters'].update(override['ros__parameters'])
    for name in ['global_costmap', 'local_costmap']:
        costmap = params[name][name]['ros__parameters']
        costmap['plugins'] = ['static_layer', 'inflation_layer']
        costmap['static_layer']['map_topic'] = '/map'
    # Custom recovery submodule may be absent. Reject trials invoking recovery.
    params['behavior_server']['ros__parameters']['backup']['plugin'] = 'nav2_behaviors/BackUp'
    if tolerance is not None:
        checker = params['controller_server']['ros__parameters']['general_goal_checker']
        checker['xy_goal_tolerance'] = tolerance
    return params


@contextmanager
def stack(out, limit, tolerance, scale):
    os.environ.update(ROS_DOMAIN_ID='186', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(out),
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for key in ['ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_NAMESPACE']:
        os.environ.pop(key, None)
    params = config(tolerance)
    filename = out / 'params.yaml'
    filename.write_text(yaml.safe_dump(params, sort_keys=False))
    children = []

    def spawn(name, *argv):
        with (out / (name + '.log')).open('w') as log:
            children.append(subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, cwd=out))

    def exe(pkg, name):
        return Path(get_package_prefix(pkg)) / 'lib' / pkg / name

    def node(pkg, name, *args):
        spawn(name, exe(pkg, name), '--ros-args', '--params-file', filename, *args)

    try:
        spawn('rsp', exe('robot_state_publisher', 'robot_state_publisher'), out / 'diagnostic.urdf')
        node('fake_vel_transform', 'fake_vel_transform_node', '-r', '__node:=fake_vel_transform',
             '-r', '/tf:=/diagnostic_transform_tf')
        spawn('relay', sys.executable, ROOT / 'tools/chassis_drive.py', '--ros-args',
              '-p', 'mode:=none', '-p', f'max_linear_speed:={limit}',
              '-p', f'linear_command_scale:={scale}')
        remap = ('-r', 'cmd_vel:=cmd_vel_controller')
        node('nav2_planner', 'planner_server')
        node('nav2_controller', 'controller_server', *remap)
        node('nav2_behaviors', 'behavior_server', *remap)
        node('nav2_velocity_smoother', 'velocity_smoother', *remap,
             '-r', 'cmd_vel_smoothed:=cmd_vel_nav2_result')
        node('nav2_bt_navigator', 'bt_navigator', '-r', 'cmd_vel:=cmd_vel_nav2_result')
        spawn('manager', exe('nav2_lifecycle_manager', 'lifecycle_manager'), '--ros-args',
              '-p', 'autostart:=true', '-p',
              'node_names:=[planner_server,controller_server,behavior_server,velocity_smoother,bt_navigator]')
        yield children
    finally:
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
        for child in children:
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
