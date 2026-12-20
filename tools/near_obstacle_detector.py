#!/usr/bin/env python3
"""Lightweight near-field obstacle point cloud for RL speed limiting / costmap.

Consumes the already self/ground-filtered MID360S cloud (`/cloud_no_self`) and
optionally a second odom-frame cloud (T100 via `t100_cloud_adapter`). Keeps only
returns close to the robot that are above the floor. Independent from
terrain_analysis so sparse dynamic-obstacle returns are not lost behind the
terrain voxel minimum-point threshold.
"""
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
import tf2_ros

POINT_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
]


def decode_xyz(msg):
    if not msg.fields or msg.point_step <= 0 or msg.width * msg.height == 0:
        return None
    step = int(msg.point_step)
    fields = {f.name: f for f in msg.fields}
    if not {'x', 'y', 'z'}.issubset(fields):
        return None
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, step)

    def col(name):
        o = int(fields[name].offset)
        return arr[:, o:o + 4].copy().view(np.float32).ravel()

    x, y, z = col('x'), col('y'), col('z')
    if not np.isfinite(x).any():
        return None
    return x, y, z


def _voxel_keys(x, y, z, voxel_size):
    """Pack quantized 3D voxel coordinates into one int64 for fast unique()."""
    step = float(voxel_size)
    ix = np.floor(x / step).astype(np.int64)
    iy = np.floor(y / step).astype(np.int64)
    iz = np.floor(z / step).astype(np.int64)
    bias = 1 << 20
    # Clamp to 21 signed bits per axis; point clouds are local (metres).
    ix = np.clip(ix, -bias, bias - 1) + bias
    iy = np.clip(iy, -bias, bias - 1) + bias
    iz = np.clip(iz, -bias, bias - 1) + bias
    return (ix.astype(np.uint64) << np.uint64(42)) | \
        (iy.astype(np.uint64) << np.uint64(21)) | iz.astype(np.uint64)


def voxel_downsample(px, py, pz, ph, voxel_size):
    if voxel_size > 0.0 and len(px):
        keys = _voxel_keys(px, py, pz, voxel_size)
        _, idx = np.unique(keys, return_index=True)
        px, py, pz, ph = px[idx], py[idx], pz[idx], ph[idx]
    return px, py, pz, ph


def filter_points(x, y, z, origin, self_radius, max_range, min_height, max_height,
                  voxel_size):
    cx, cy, cz = origin
    dx = x - cx
    dy = y - cy
    r2 = dx * dx + dy * dy
    height = z - cz
    keep = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z) &
            (r2 > self_radius * self_radius) &
            (r2 <= max_range * max_range) &
            (height >= min_height) & (height <= max_height))
    if not keep.any():
        empty = np.empty(0, dtype=np.float32)
        return empty, empty, empty, empty
    px, py, pz, ph = x[keep], y[keep], z[keep], height[keep]
    return voxel_downsample(px, py, pz, ph, voxel_size)


def pack_cloud(points, header):
    """points: (N, 4) float array x,y,z,intensity."""
    pts = np.asarray(points, dtype='<f4')
    if pts.ndim != 2 or pts.shape[0] == 0:
        pts = np.empty((0, 4), dtype='<f4')
    cloud = PointCloud2()
    cloud.header = header
    cloud.height = 1
    cloud.width = int(pts.shape[0])
    cloud.fields = POINT_FIELDS
    cloud.is_bigendian = False
    cloud.point_step = 16
    cloud.row_step = 16 * int(pts.shape[0])
    cloud.is_dense = True
    cloud.data = np.ascontiguousarray(pts).tobytes()
    return cloud


class NearObstacleDetector(Node):
    def __init__(self):
        super().__init__('near_obstacle_detector')
        self.declare_parameter('input_topic', '/cloud_no_self')
        self.declare_parameter('extra_topic', '')
        self.declare_parameter('output_topic', '/near_obstacle_cloud')
        self.declare_parameter('max_range', 3.0)
        self.declare_parameter('min_height', 0.13)
        self.declare_parameter('max_height', 1.5)
        self.declare_parameter('voxel_size', 0.08)
        self.declare_parameter('self_radius', 0.50)
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('map_frame', 'odom')
        self.declare_parameter('source_timeout', 0.5)

        self.max_range = float(self.get_parameter('max_range').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.voxel_size = max(0.0, float(self.get_parameter('voxel_size').value))
        self.self_radius = max(0.0, float(self.get_parameter('self_radius').value))
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.extra_topic = str(self.get_parameter('extra_topic').value)
        self.source_timeout = max(0.0, float(self.get_parameter('source_timeout').value))

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('output_topic').value), qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sources = {}
        self.sub = self.create_subscription(
            PointCloud2, str(self.get_parameter('input_topic').value),
            lambda msg: self.on_cloud(msg, 'mid'), qos)
        if self.extra_topic:
            self.extra_sub = self.create_subscription(
                PointCloud2, self.extra_topic,
                lambda msg: self.on_cloud(msg, 'extra'), qos)
        self.get_logger().info(
            'near-obstacle-detector: r<=%.2fm height=[%.2f, %.2f]m voxel %.2fm extra=%s'
            % (self.max_range, self.min_height, self.max_height, self.voxel_size,
               self.extra_topic or 'off'))

    def _base_origin(self, cloud_frame, stamp):
        try:
            tr = self.tf_buffer.lookup_transform(cloud_frame, self.base_frame, stamp)
            return tr.transform.translation
        except Exception:
            try:
                tr = self.tf_buffer.lookup_transform(
                    cloud_frame, self.base_frame, rclpy.time.Time())
                return tr.transform.translation
            except Exception:
                return None

    def _filter_message(self, msg):
        decoded = decode_xyz(msg)
        if decoded is None:
            return None
        x, y, z = decoded
        origin = self._base_origin(msg.header.frame_id, msg.header.stamp)
        if origin is None:
            return None
        pts = filter_points(x, y, z, (float(origin.x), float(origin.y), float(origin.z)),
                            self.self_radius, self.max_range,
                            self.min_height, self.max_height, 0.0)
        return np.column_stack(pts).astype('<f4') if len(pts[0]) else np.empty((0, 4), dtype='<f4')

    def on_cloud(self, msg, source='mid'):
        if not msg.fields or msg.point_step <= 0 or msg.width * msg.height == 0:
            # A fresh empty frame still updates the source stamp so stale points
            # from that sensor expire instead of blocking the merged cloud.
            if source in self.sources and msg.width * msg.height == 0:
                self.sources[source] = (time.monotonic(), np.empty((0, 4), dtype='<f4'))
                self._publish_merged(msg)
            return
        filtered = self._filter_message(msg)
        if filtered is None:
            return
        now = time.monotonic()
        self.sources[source] = (now, filtered)
        self._publish_merged(msg)

    def _publish_merged(self, msg):
        now = time.monotonic()
        parts = []
        for t, pts in list(self.sources.values()):
            if self.source_timeout > 0.0 and now - t > self.source_timeout:
                continue
            if len(pts):
                parts.append(pts)
        if parts:
            merged = np.vstack(parts)
            px, py, pz, ph = merged[:, 0], merged[:, 1], merged[:, 2], merged[:, 3]
            px, py, pz, ph = voxel_downsample(px, py, pz, ph, self.voxel_size)
            out = np.column_stack((px, py, pz, ph)).astype('<f4')
        else:
            out = np.empty((0, 4), dtype='<f4')
        self.pub.publish(pack_cloud(out, msg.header))


def main():
    from nav_sensor_spin import run_sensor
    try:
        run_sensor(NearObstacleDetector)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
