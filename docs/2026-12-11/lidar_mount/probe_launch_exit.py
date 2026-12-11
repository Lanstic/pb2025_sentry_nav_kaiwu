"""Compare process exit and launch-wide shutdown with an empty ROS 2 container."""

import argparse
import signal
import sys
import time

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown, matches_action
from launch.events.process import SignalProcess
from launch_ros.actions import Node


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('container', 'parent'))
    mode = parser.parse_args().mode
    start_time = time.monotonic()
    events = []

    def record(name, detail):
        events.append(name)
        print(f'{time.monotonic() - start_time:.3f}s {name} {detail}'.rstrip(), flush=True)
        return []

    container = Node(package='rclcpp_components', executable='component_container_isolated',
                     name='offline_probe_container')
    sibling = ExecuteProcess(cmd=[sys.executable, '-c', 'import time; time.sleep(15)'], name='sibling')
    fault = (SignalProcess(process_matcher=matches_action(container), signal_number=signal.SIGKILL)
             if mode == 'container' else Shutdown(reason='injected launch shutdown'))
    description = LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=container,
                                           on_exit=lambda e, _: record('container_exit', e.returncode))),
        RegisterEventHandler(OnProcessExit(target_action=sibling,
                                           on_exit=lambda e, _: record('sibling_exit', e.returncode))),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda e, _: record('launch_shutdown', e.reason))),
        container,
        sibling,
        TimerAction(period=.75, actions=[EmitEvent(event=fault)]),
        TimerAction(period=1.50, actions=[EmitEvent(event=Shutdown(reason='test cleanup'))]),
    ])
    service = LaunchService()
    service.include_launch_description(description)
    if service.run() != 0:
        raise RuntimeError('Test launch returned an error')
    if mode == 'container':
        if events != ['container_exit', 'launch_shutdown', 'sibling_exit']:
            raise RuntimeError(f'Expected the sibling to survive until cleanup, observed {events}')
    elif (events[:1] != ['launch_shutdown'] or len(events) != 3
          or set(events[1:]) != {'container_exit', 'sibling_exit'}):
        raise RuntimeError(f'Expected launch shutdown before the two child exits, observed {events}')


if __name__ == '__main__':
    main()
