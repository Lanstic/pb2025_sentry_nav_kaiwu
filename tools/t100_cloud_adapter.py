#!/usr/bin/env python3
"""Transform the T100 point cloud into the odom frame for the obstacle pipeline.

The T100 driver publishes raw sensor-frame PointCloud2 (`/t100/points`).  Both
lidars are rigidly mounted on the gimbal, so the T100-to-odom transform must
only use the Point-LIO gimbal pose (`/lidar_odometry`, odom -> front_mid360)
and the static CAD mount (`front_mid360 -> t100_link`).  It deliberately does
not use the Nav2 TF chain odom -> base_footprint -> gimbal_yaw, whose encoder
joint can be 40 ms stale during chassis spin.  Output `/t100/cloud_odom` is
limited to the near field, height-gated and voxel-downsampled before the near
obstacle detector consumes it.  Point-LIO / small_gicp stay on MID360S-only
topics and are not fed T100 data.
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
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
    if hasattr(rotation, 'x'):
        q = (rotation.x, rotation.y, rotation.z, rotation.w)
    else:
        q = tuple(rotation)
    rx, ry, rz = rotate_by_quaternion(x, y, z, *q)
    tx, ty, tz = translation
    return rx + tx, ry + ty, rz + tz, intensity


def compose_transforms(x, y, z, intensity, first_t, first_q, second_t, second_q):
    """Apply second transform then first transform (first_T * second_T)."""
    x, y, z, intensity = transform_cloud(
        x, y, z, intensity, second_t, second_q)
    return transform_cloud(x, y, z, intensity, first_t, first_q)


def voxel_downsample(x, y, z, intensity, voxel_size):
    if voxel_size <= 0.0 or len(x) == 0:
        return x, y, z, intensity
    step = float(voxel_size)
    ix = np.floor(x / step).astype(np.int64)
    iy = np.floor(y / step).astype(np.int64)
    iz = np.floor(z / step).astype(np.int64)
    bias = 1 << 20
    ix = np.clip(ix, -bias, bias - 1) + bias
    iy = np.clip(iy, -bias, bias - 1) + bias
    iz = np.clip(iz, -bias, bias - 1) + bias
    keys = ((ix.astype(np.uint64) << np.uint64(42)) |
            (iy.astype(np.uint64) << np.uint64(21)) |
            iz.astype(np.uint64))
    _, idx = np.unique(keys, return_index=True)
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
        self.declare_parameter('odometry_topic', '/lidar_odometry')
        self.declare_parameter('odometry_child_frame', 'front_mid360')
        self.declare_parameter('t100_frame', 't100_link')
        self.declare_parameter('target_frame', 'odom')
        self.declare_parameter('max_range', 3.5)
        self.declare_parameter('min_height', 0.05)
        self.declare_parameter('max_height', 1.8)
        self.declare_parameter('voxel_size', 0.08)

        self.input_topic = str(self.get_parameter('input_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.odometry_topic = str(self.get_parameter('odometry_topic').value)
        self.odometry_child_frame = str(self.get_parameter('odometry_child_frame').value)
        self.t100_frame = str(self.get_parameter('t100_frame').value)
        self.target_frame = str(self.get_parameter('target_frame').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.voxel_size = max(0.0, float(self.get_parameter('voxel_size').value))

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        odom_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(PointCloud2, self.output_topic, qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self.on_cloud, qos)
        self.odom_sub = self.create_subscription(
            Odometry, self.odometry_topic, self.on_odometry, odom_qos)
        self.odom_pose = None
        self.mount = None
        self._last_warn = 0.0
        self.get_logger().info(
            't100-cloud-adapter: %s -> %s (%s), odom=%s child=%s t100=%s, '
            'r<=%.1fm h=[%.2f,%.2f] voxel %.2fm'
            % (self.input_topic, self.output_topic, self.target_frame,
               self.odometry_topic, self.odometry_child_frame, self.t100_frame,
               self.max_range, self.min_height, self.max_height, self.voxel_size))

    def on_odometry(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.odom_pose = ((float(p.x), float(p.y), float(p.z)),
                          (float(q.x), float(q.y), float(q.z), float(q.w)))

    def _mount_transform(self):
        if self.mount is not None:
            return self.mount
        try:
            tf = self.tf_buffer.lookup_transform(
                self.odometry_child_frame, self.t100_frame, rclpy.time.Time())
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        self.mount = ((float(t.x), float(t.y), float(t.z)),
                      (float(q.x), float(q.y), float(q.z), float(q.w)))
        return self.mount

    def on_cloud(self, msg):
        decoded = decode_pointcloud(msg)
        if decoded is None:
            return
        x, y, z, intensity = decoded
        mount = self._mount_transform()
        if self.odom_pose is None or mount is None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_warn > 2.0:
                self._last_warn = now
                self.get_logger().warning(
                    'gimbal odom (%s) or static %s->%s not ready, dropping T100 frame'
                    % (self.odometry_topic, self.odometry_child_frame, self.t100_frame))
            return
        odom_t, odom_q = self.odom_pose
        mount_t, mount_q = mount
        # Cheap sensor-frame radius prefilter: anything farther than the task
        # radius plus the mount offset cannot enter the near-field output.
        # Skipping far T100 returns before the rotations saves significant CPU
        # on 17k-point frames.
        sensor_limit = self.max_range + 0.5
        near_sensor = (x * x + y * y + z * z) <= sensor_limit * sensor_limit
        if near_sensor.any():
            x, y, z, intensity = x[near_sensor], y[near_sensor], z[near_sensor], intensity[near_sensor]
        else:
            x = y = z = intensity = np.empty(0, dtype=np.float32)
        # odom <- front_mid360/gimbal (Point-LIO) times front/gimbal <- t100_link.
        mx, my, mz, intensity = compose_transforms(
            x, y, z, intensity, odom_t, odom_q, mount_t, mount_q)
        b = odom_t
        dx = mx - b[0]
        dy = my - b[1]
        r2 = dx * dx + dy * dy
        height = mz - b[2]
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
