#!/usr/bin/env python3
"""Lightweight near-field obstacle point cloud for RL speed limiting.

Consumes the already self/ground-filtered cloud and keeps only returns close
to the robot that are above the floor.  It is intentionally independent from
terrain_analysis so sparse dynamic-obstacle returns are not lost behind the
terrain voxel minimum-point threshold.
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
import tf2_ros


class NearObstacleDetector(Node):
    def __init__(self):
        super().__init__('near_obstacle_detector')
        self.declare_parameter('input_topic', '/cloud_no_self')
        self.declare_parameter('output_topic', '/near_obstacle_cloud')
        self.declare_parameter('max_range', 3.0)
        self.declare_parameter('min_height', 0.13)
        self.declare_parameter('max_height', 1.5)
        self.declare_parameter('voxel_size', 0.08)
        self.declare_parameter('self_radius', 0.50)
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('map_frame', 'odom')

        self.max_range = float(self.get_parameter('max_range').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.voxel_size = max(0.0, float(self.get_parameter('voxel_size').value))
        self.self_radius = max(0.0, float(self.get_parameter('self_radius').value))
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('output_topic').value), qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(
            PointCloud2, str(self.get_parameter('input_topic').value),
            self.on_cloud, qos)
        self.get_logger().info(
            'near-obstacle-detector: r<=%.2fm height=[%.2f, %.2f]m voxel %.2fm'
            % (self.max_range, self.min_height, self.max_height, self.voxel_size))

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

    def on_cloud(self, msg):
        if not msg.fields or msg.point_step <= 0 or msg.width * msg.height == 0:
            return
        step = int(msg.point_step)
        fields = {f.name: f for f in msg.fields}
        if not {'x', 'y', 'z'}.issubset(fields):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, step)
        def col(name):
            o = int(fields[name].offset)
            return arr[:, o:o + 4].copy().view(np.float32).ravel()
        x, y, z = col('x'), col('y'), col('z')
        if not np.isfinite(x).any():
            return
        origin = self._base_origin(msg.header.frame_id, msg.header.stamp)
        cx = float(origin.x) if origin is not None else 0.0
        cy = float(origin.y) if origin is not None else 0.0
        cz = float(origin.z) if origin is not None else 0.0
        dx = x - cx
        dy = y - cy
        r2 = dx * dx + dy * dy
        height = z - cz
        keep = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z) &
                (r2 > self.self_radius * self.self_radius) &
                (r2 <= self.max_range * self.max_range) &
                (height >= self.min_height) & (height <= self.max_height))
        if keep.any():
            px, py, pz, ph = x[keep], y[keep], z[keep], height[keep]
            if self.voxel_size > 0.0:
                keys = np.floor(np.column_stack((px, py, pz)) / self.voxel_size).astype(np.int64)
                _, idx = np.unique(keys, axis=0, return_index=True)
                px, py, pz, ph = px[idx], py[idx], pz[idx], ph[idx]
        else:
            px = py = pz = ph = np.empty(0, dtype=np.float32)

        n = int(len(px))
        out = np.empty((n, 4), dtype='<f4')
        if n:
            out[:, 0] = px
            out[:, 1] = py
            out[:, 2] = pz
            out[:, 3] = ph
        cloud = PointCloud2()
        cloud.header = msg.header
        cloud.height = 1
        cloud.width = n
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 16
        cloud.row_step = 16 * n
        cloud.is_dense = True
        cloud.data = out.tobytes()
        self.pub.publish(cloud)


def main():
    from nav_sensor_spin import run_sensor
    try:
        run_sensor(NearObstacleDetector)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
