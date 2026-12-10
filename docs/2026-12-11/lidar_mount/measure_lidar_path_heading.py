"""Measure the logged LiDAR +Y direction against a Nav2 path in a SQLite ROS bag."""

import argparse
import csv
import json
import math
import sqlite3
from bisect import bisect_right
from collections import Counter
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Path as NavPath
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def projected_heading(q):
    """Heading of the local +Y unit vector projected onto the path plane."""
    x = 2 * (q.x * q.y - q.w * q.z)
    y = 1 - 2 * (q.x * q.x + q.z * q.z)
    if math.hypot(x, y) < 1e-6:
        raise ValueError('LiDAR +Y has no horizontal projection')
    return math.atan2(y, x)


def path_geometry(points):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    edges = points[1:] - points[:-1]
    squared_lengths = np.sum(edges * edges, axis=1)
    valid = squared_lengths > 1e-12
    return points[:-1][valid], edges[valid], squared_lengths[valid]


def nearest_tangent(geometry, position):
    origins, edges, squared_lengths = geometry
    offsets = np.asarray(position) - origins
    fractions = np.clip(np.sum(offsets * edges, axis=1) / squared_lengths, 0, 1)
    error_vectors = offsets - edges * fractions[:, None]
    distances = np.linalg.norm(error_vectors, axis=1)
    index = int(distances.argmin())
    following = index + 1
    if following < len(edges) and fractions[index] == 1.0 and fractions[following] == 0.0:
        if np.linalg.norm(origins[index] + edges[index] - origins[following]) < 1e-6:
            if math.isclose(distances[index], distances[following], abs_tol=1e-9):
                index = following
    return math.atan2(edges[index, 1], edges[index, 0]), float(distances[index])


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def read_bag(files, path_topic, base):
    plans = {}
    dynamic_tf = []
    static_tf = []
    samples = set()
    for file in files:
        with sqlite3.connect(file.resolve().as_uri() + '?mode=ro', uri=True) as db:
            messages = db.execute('''SELECT t.name, m.data FROM messages m
                JOIN topics t ON t.id = m.topic_id WHERE t.name IN (?, '/tf', '/tf_static')
                ORDER BY m.timestamp''', (path_topic,))
            for topic, data in messages:
                if topic == path_topic:
                    path = deserialize_message(data, NavPath)
                    if path.header.frame_id:
                        geometry = path_geometry([(p.pose.position.x, p.pose.position.y) for p in path.poses])
                        plans[stamp_ns(path.header.stamp)] = (path.header.frame_id, geometry)
                    continue
                transforms = deserialize_message(data, TFMessage).transforms
                if topic == '/tf_static':
                    static_tf.extend(transforms)
                else:
                    dynamic_tf.extend(transforms)
                    samples.update(stamp_ns(t.header.stamp) for t in transforms if t.child_frame_id == base)
    return plans, dynamic_tf, static_tf, sorted(samples)


def measure(args, files):
    plans, dynamic, static, times = read_bag(files, args.path_topic, args.base_frame)
    if not plans or not times:
        raise SystemExit('The bag needs the plan topic and dynamic TF for the chassis')
    cache_time = Duration(nanoseconds=times[-1] - times[0] + 2_000_000_000)
    tf = Buffer(cache_time=cache_time)
    for transform in static:
        tf.set_transform_static(transform, 'rosbag')
    for transform in dynamic:
        tf.set_transform(transform, 'rosbag')

    rows = []
    skipped = Counter()
    plan_times = sorted(plans)
    previous = None
    for when in times:
        index = bisect_right(plan_times, when) - 1
        if index < 0 or when - plan_times[index] > args.max_plan_age * 1e9:
            skipped['missing_or_stale_plan'] += 1
            continue
        plan_stamp = plan_times[index]
        frame, geometry = plans[plan_stamp]
        if not len(geometry[0]):
            skipped['no_path_segment'] += 1
            continue
        stamp = Time(nanoseconds=when)
        try:
            chassis = tf.lookup_transform(frame, args.base_frame, stamp).transform
            sensor = tf.lookup_transform(frame, args.sensor_frame, stamp).transform
        except TransformException:
            skipped['missing_synchronized_tf'] += 1
            continue
        try:
            lidar_heading = projected_heading(sensor.rotation)
            base_heading = projected_heading(chassis.rotation)
        except ValueError:
            skipped['no_horizontal_projection'] += 1
            continue
        rate = None
        if previous and previous[0] == frame and 0 < when - previous[1] <= 200_000_000:
            rate = wrap(base_heading - previous[2]) / ((when - previous[1]) / 1e9)
        previous = (frame, when, base_heading)
        if args.min_spin and (rate is None or abs(rate) < args.min_spin):
            skipped['below_spin_threshold'] += 1
            continue
        point = chassis.translation
        tangent, distance = nearest_tangent(geometry, (point.x, point.y))
        error = wrap(lidar_heading - tangent)
        rows.append((when, plan_stamp, point.x, point.y, math.degrees(tangent),
                     math.degrees(lidar_heading), math.degrees(error), rate, distance))

    numbers = {'plan_messages': len(plans), 'samples': len(rows), 'skipped': dict(skipped)}
    if rows:
        errors = np.abs([row[6] for row in rows])
        numbers.update(abs_error_median_deg=float(np.median(errors)),
                       abs_error_p95_deg=float(np.percentile(errors, 95)),
                       abs_error_max_deg=float(errors.max()))
    if args.csv:
        with args.csv.open('w', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(('stamp_ns', 'plan_stamp_ns', 'x_m', 'y_m', 'tangent_deg',
                             'lidar_y_axis_deg', 'error_deg', 'chassis_yaw_rate_rad_s', 'distance_to_path_m'))
            writer.writerows(rows)
    print(json.dumps(numbers, indent=2))
    return 0 if rows else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--path-topic', default='/plan')
    parser.add_argument('--base-frame', default='base_footprint')
    parser.add_argument('--sensor-frame', default='independent_lidar_yaw_calibrated')
    parser.add_argument('--max-plan-age', type=float, default=2.0, help='Maximum plan age in seconds')
    parser.add_argument('--min-spin', type=float, default=0., help='Minimum absolute chassis yaw rate in rad/s')
    parser.add_argument('--csv', type=Path, help='Write the time-aligned measurements to CSV')
    args = parser.parse_args()
    files = sorted(args.bag.glob('*.db3')) if args.bag.is_dir() else [args.bag]
    if not files or any(not path.is_file() or path.suffix != '.db3' for path in files):
        parser.error('provide an existing SQLite ROS bag')
    if not math.isfinite(args.max_plan_age) or not math.isfinite(args.min_spin):
        parser.error('plan age and spin threshold must be finite')
    if args.max_plan_age <= 0 or args.min_spin < 0:
        parser.error('plan age must be positive and spin threshold nonnegative')
    rclpy.init()
    try:
        return measure(args, files)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
