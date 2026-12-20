#!/usr/bin/env python3
"""Transform the T100 point cloud into the odom frame for the obstacle pipeline.

The T100 driver publishes raw sensor-frame PointCloud2 (`/t100/points`).  The
mount transform (`gimbal_yaw -> t100_link`) and the encoded gimbal pose come
from TF.  Output `/t100/cloud_odom` is limited to the near field, height-gated
and voxel-downsampled before the near obstacle detector consumes it.  Point-LIO
/ small_gicp stay on the MID360S-only topics and are not fed T100 data.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import tf2_ros


def decode_pointcloud(msg):
    if not msg.fields or msg.point_step <= 0 or msg.width * msg.height == 0:
        return None
    step = int(msg.point_step)
    fields = {f.name: f for f in msg.fields}
    if not {'x', 'y', 'z'}.issubset(fields):
        return None
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, step)

    def col(name, default=None):
        if name not in fields:
            return np.full(arr.shape[0], default, dtype=np.float32)
        o = int(fields[name].offset)
        return arr[:, o:o + 4].copy().view(np.float32).ravel()

    x, y, z = col('x'), col('y'), col('z')
    intensity = col('intensity', 0.0)
    finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if not finite.any():
        return None
    return x[finite], y[finite], z[finite], intensity[finite]


def rotate_by_quaternion(x, y, z, qx, qy, qz, qw):
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    rx = x + qw * tx + (qy * tz - qz * ty)
    ry = y + qw * ty + (qz * tx - qx * tz)
    rz = z + qw * tz + (qx * ty - qy * tx)
    return rx, ry, rz


def transform_cloud(x, y, z, intensity, translation, rotation):
    q = (rotation.x, rotation.y, rotation.z, rotation.w)
    rx, ry, rz = rotate_by_quaternion(x, y, z, *q)
    tx, ty, tz = translation
    return rx + tx, ry + ty, rz + tz, intensity


def voxel_downsample(x, y, z, intensity, voxel_size):
    if voxel_size <= 0.0 or len(x) == 0:
        return x, y, z, intensity
    keys = np.floor(np.column_stack((x, y, z)) / voxel_size).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return x[idx], y[idx], z[idx], intensity[idx]


def pack_cloud(x, y, z, intensity, header):
    n = int(len(x))
    out = np.empty((n, 4), dtype='<f4')
    if n:
        out[:, 0] = x
        out[:, 1] = y
        out[:, 2] = z
        out[:, 3] = intensity
    cloud = PointCloud2()
    cloud.header = header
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
    return cloud


class T100CloudAdapter(Node):
    def __init__(self):
        super().__init__('t100_cloud_adapter')
        self.declare_parameter('input_topic', '/t100/points')
        self.declare_parameter('output_topic', '/t100/cloud_odom')
        self.declare_parameter('target_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('max_range', 3.5)
        self.declare_parameter('min_height', 0.05)
        self.declare_parameter('max_height', 1.8)
        self.declare_parameter('voxel_size', 0.08)

        self.input_topic = str(self.get_parameter('input_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.target_frame = str(self.get_parameter('target_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.voxel_size = max(0.0, float(self.get_parameter('voxel_size').value))

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(PointCloud2, self.output_topic, qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self.on_cloud, qos)
        self._last_warn = 0.0
        self.get_logger().info(
            't100-cloud-adapter: %s -> %s (%s), r<=%.1fm h=[%.2f,%.2f] voxel %.2fm'
            % (self.input_topic, self.output_topic, self.target_frame,
               self.max_range, self.min_height, self.max_height, self.voxel_size))

    def _lookup(self, parent, child, stamp):
        try:
            return self.tf_buffer.lookup_transform(parent, child, stamp)
        except Exception:
            try:
                return self.tf_buffer.lookup_transform(
                    parent, child, rclpy.time.Time())
            except Exception:
                return None

    def on_cloud(self, msg):
        decoded = decode_pointcloud(msg)
        if decoded is None:
            return
        x, y, z, intensity = decoded
        frame = msg.header.frame_id or 't100_link'
        tf = self._lookup(self.target_frame, frame, msg.header.stamp)
        base = self._lookup(self.target_frame, self.base_frame, msg.header.stamp)
        if tf is None or base is None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_warn > 2.0:
                self._last_warn = now
                self.get_logger().warning(
                    'TF %s->%s or %s->%s not ready, dropping T100 frame'
                    % (self.target_frame, frame, self.target_frame, self.base_frame))
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        mx, my, mz, intensity = transform_cloud(
            x, y, z, intensity, (t.x, t.y, t.z), q)
        b = base.transform.translation
        dx = mx - b.x
        dy = my - b.y
        r2 = dx * dx + dy * dy
        height = mz - b.z
        keep = ((r2 <= self.max_range * self.max_range) &
                (height >= self.min_height) & (height <= self.max_height))
        if keep.any():
            mx, my, mz, intensity = voxel_downsample(
                mx[keep], my[keep], mz[keep], intensity[keep], self.voxel_size)
        else:
            mx = my = mz = intensity = np.empty(0, dtype=np.float32)
        header = Header()
        header.frame_id = self.target_frame
        header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(pack_cloud(mx, my, mz, intensity, header))


def main():
    from nav_sensor_spin import run_sensor
    try:
        run_sensor(T100CloudAdapter)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
