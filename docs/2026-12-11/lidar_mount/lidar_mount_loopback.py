"""Replay Nav2 paths with a synthetic spinning base and an independent LiDAR mount."""

import argparse
import json
import math
import os
import time
from pathlib import Path

import numpy as np


def sample_path(points, distances):
    """Sample a directed polyline by arc length, using the outgoing edge at a corner."""
    points = np.asarray(points, dtype=float)
    points = points[np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9]]
    if len(points) < 2:
        raise ValueError('A tangent requires two distinct path points')
    edges = np.diff(points, axis=0)
    lengths = np.linalg.norm(edges, axis=1)
    stations = np.r_[0.0, lengths.cumsum()]
    distances = np.clip(distances, 0.0, stations[-1])
    index = np.searchsorted(stations, distances, side='right') - 1
    index = np.minimum(index, len(edges) - 1)
    fraction = (distances - stations[index]) / lengths[index]
    xy = points[index] + edges[index] * fraction[:, None]
    return xy, np.arctan2(edges[index, 1], edges[index, 0])


def simulate_mount(seconds, heading, spin, joint_speed):
    chassis_yaw = seconds * spin
    goal = np.unwrap(heading) - chassis_yaw - math.pi / 2
    joint_yaw = np.empty_like(goal)
    limited = np.zeros(len(goal), dtype=bool)
    joint_yaw[0] = goal[0]
    for index, max_step in enumerate(np.diff(seconds) * joint_speed, start=1):
        pending = goal[index] - joint_yaw[index - 1]
        limited[index] = abs(pending) > max_step + 1e-10
        joint_yaw[index] = joint_yaw[index - 1] + min(max_step, max(-max_step, pending))
    difference = chassis_yaw + joint_yaw + math.pi / 2 - heading
    error = np.arctan2(np.sin(difference), np.cos(difference))
    return chassis_yaw, joint_yaw, error, limited


def scenario(name):
    # The chassis follows the saved geometry at a prescribed 0.50 m/s.
    speed = 0.50
    if name == 'replan':
        first = np.array([[0., 0.], [3., 0.]])
        second = np.array([[1., 0.], [1., 2.]])
        seconds = np.arange(701) * .01
        change = 200
        xy_a, yaw_a = sample_path(first, seconds[:change] * speed)
        xy_b, yaw_b = sample_path(second, (seconds[change:] - seconds[change]) * speed)
        return seconds, np.vstack((xy_a, xy_b)), np.r_[yaw_a, yaw_b], (first, second), change
    data = json.loads(Path(__file__).with_name('final.json').read_text())
    trial = next(trial for trial in data if trial['name'] == name and trial['status'] == 4)
    path = np.asarray(trial['plan'])
    duration = trial['path_m'] / speed + 1.0
    seconds = np.arange(math.ceil(duration / .01) + 1) * .01
    xy, heading = sample_path(path, seconds * speed)
    return seconds, xy, heading, (path,), len(seconds)


def show_in_rviz(seconds, xy, heading, chassis_yaw, joint_yaw, paths, change):
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '169':
        raise SystemExit('Set ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=169 for the isolated demo')

    import rclpy
    from geometry_msgs.msg import Point, PoseStamped, TransformStamped
    from nav_msgs.msg import Path as NavPath
    from rclpy.executors import ExternalShutdownException
    from tf2_ros import TransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init()
    node = rclpy.create_node('independent_lidar_mount_demo')
    tf = TransformBroadcaster(node)
    path_pub = node.create_publisher(NavPath, '/lidar_mount_demo/path', 5)
    arrow_pub = node.create_publisher(MarkerArray, '/lidar_mount_demo/directions', 5)
    world, base, lidar = 'lidar_demo_map', 'lidar_demo_chassis', 'lidar_demo_sensor'
    started = time.monotonic()

    def transform(parent, child, position, yaw, stamp):
        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.header.stamp = stamp
        msg.child_frame_id = child
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = position
        msg.transform.rotation.z = math.sin(yaw / 2)
        msg.transform.rotation.w = math.cos(yaw / 2)
        return msg

    def arrow(index, at, yaw, length, color, stamp):
        marker = Marker()
        marker.header.frame_id = world
        marker.header.stamp = stamp
        marker.ns = 'horizontal_axes'
        marker.id = index
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.points = [Point(x=at[0], y=at[1], z=0.3), Point(
            x=at[0] + length * math.cos(yaw), y=at[1] + length * math.sin(yaw), z=0.3)]
        marker.scale.x, marker.scale.y, marker.scale.z = 0.025, 0.055, 0.07
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        return marker

    def publish():
        elapsed = (time.monotonic() - started) % (seconds[-1] + 0.75)
        i = min(int(elapsed / .01), len(seconds) - 1)
        stamp = node.get_clock().now().to_msg()
        x, y = map(float, xy[i])
        tf.sendTransform([
            transform(world, base, (x, y, 0.0), chassis_yaw[i], stamp),
            transform(base, lidar, (0.0, 0.0, 0.3), joint_yaw[i], stamp),
        ])
        active_path = paths[int(i >= change)]
        route = NavPath()
        route.header.frame_id = world
        route.header.stamp = stamp
        for px, py in active_path:
            pose = PoseStamped()
            pose.header = route.header
            pose.pose.position.x, pose.pose.position.y = float(px), float(py)
            pose.pose.orientation.w = 1.0
            route.poses.append(pose)
        path_pub.publish(route)
        actual = chassis_yaw[i] + joint_yaw[i] + math.pi / 2
        arrow_pub.publish(MarkerArray(markers=[
            arrow(0, (x, y), heading[i], 0.85, (0.15, 0.5, 1.0), stamp),
            arrow(1, (x, y), actual, 0.58, (0.2, 1.0, 0.35), stamp),
            arrow(2, (x, y), chassis_yaw[i], 0.32, (1.0, 0.5, 0.1), stamp),
        ]))

    node.create_timer(1 / 30, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('straight', 'corner', 'replan'))
    parser.add_argument('--spin', type=float, default=4.0, help='Simulated chassis yaw rate, rad/s')
    parser.add_argument('--mount-speed', type=float, default=6.0, help='Simulated relative yaw limit, rad/s')
    parser.add_argument('--rviz', action='store_true', help='Loop the selected case in private ROS domain 169')
    args = parser.parse_args()
    if not math.isfinite(args.spin) or not math.isfinite(args.mount_speed) or args.mount_speed <= 0:
        parser.error('spin must be finite and mount speed must be finite and positive')
    if args.rviz and not args.case:
        parser.error('--rviz requires --case')

    cases = (args.case,) if args.case else ('straight', 'corner', 'replan')
    for name in cases:
        seconds, xy, heading, paths, change = scenario(name)
        chassis_yaw, joint_yaw, error, limited = simulate_mount(seconds, heading, args.spin, args.mount_speed)
        degrees = np.degrees(np.abs(error))
        print(f'{name:8} P95={np.percentile(degrees, 95):6.2f}° max={degrees.max():6.2f}° '
              f'rate_limited={limited[1:].mean():.1%}', flush=True)
        if name == 'replan':
            settled = np.flatnonzero(degrees[change:] <= 5.0)
            settle_time = seconds[change + settled[0]] - seconds[change] if len(settled) else math.inf
            print(f'         time_to_5_deg={settle_time:.2f}s', flush=True)
        if args.rviz:
            show_in_rviz(seconds, xy, heading, chassis_yaw, joint_yaw, paths, change)


if __name__ == '__main__':
    main()
