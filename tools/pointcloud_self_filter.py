#!/usr/bin/env python3
"""本体点云过滤（Self-Filter）：剔除落在机器人本体圆柱内的点云。

为什么要做这一步
----------------
侧装雷达（420 mm，云台左侧）会扫到车体自身。原做法是抬高
`pointcloud_to_laserscan` 的全局 min_height 来躲开身体，但那会连带丢掉
低矮障碍物（围挡底座、地面杂物）。正确做法是只在"机器人本体圆柱"内剔除：

    圆柱：圆心 = base_footprint 在水平面的投影
          半径 R = 0.50 m
          高度 z ∈ [0.0, 1.0] m（相对地面，即 base_footprint 的 z）

外部点（围挡墙面、距中心 > 0.5 m 的低矮物体）完整保留。

实现要点
--------
点云在 `odom` 帧，所以不搬点云（贵），而是把圆柱中心换算到点云帧
（查 TF odom -> base_footprint），再逐点判定。numpy 向量化，749 点级别开销可忽略。

参数
----
    ~robot_radius  (0.50)  圆柱半径
    ~z_min/~z_max  (0.0/1.0)  相对地面的高度范围
    ~input_topic   (/registered_scan)
    ~output_topic  (/cloud_no_self)
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
import tf2_ros


class SelfFilter(Node):
    def __init__(self):
        super().__init__("pointcloud_self_filter")
        self.declare_parameter("input_topic", "/registered_scan")
        self.declare_parameter("output_topic", "/cloud_no_self")
        self.declare_parameter("robot_radius", 0.50)
        self.declare_parameter("z_min", 0.0)
        self.declare_parameter("z_max", 1.0)
        self.declare_parameter("map_frame", "odom")

        self.radius = float(self.get_parameter("robot_radius").value)
        self.z_min = float(self.get_parameter("z_min").value)
        self.z_max = float(self.get_parameter("z_max").value)
        self.frame = str(self.get_parameter("map_frame").value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(
            PointCloud2, str(self.get_parameter("output_topic").value), qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(
            PointCloud2, str(self.get_parameter("input_topic").value), self.on_cloud, qos)
        self.stats = [0, 0]
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            "self-filter: r=%.2fm z=[%.2f, %.2f]m" % (self.radius, self.z_min, self.z_max))

    def report(self):
        if self.stats[0]:
            self.get_logger().info(
                "self-filter: 输入 %d / 剔除 %d (%.1f%%)"
                % (self.stats[0], self.stats[1], 100.0 * self.stats[1] / self.stats[0]))

    def robot_center(self, cloud_frame, stamp):
        # 圆柱中心 = base_footprint 原点，换算到点云所在帧
        try:
            tr = self.tf_buffer.lookup_transform(cloud_frame, "base_footprint", stamp)
        except Exception:
            try:
                tr = self.tf_buffer.lookup_transform(
                    cloud_frame, "base_footprint", rclpy.time.Time())
            except Exception:
                return None
        t = tr.transform.translation
        return float(t.x), float(t.y), float(t.z)

    def on_cloud(self, msg):
        if not msg.fields:
            return
        step = msg.point_step
        if step == 0 or msg.width * msg.height == 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, step)
        off = {f.name: f.offset for f in msg.fields}
        if not {"x", "y", "z"}.issubset(off):
            self.pub.publish(msg)
            return

        def col(name):
            o = off[name]
            return arr[:, o:o + 4].copy().view(np.float32).ravel()

        c = self.robot_center(msg.header.frame_id, msg.header.stamp)
        if c is None:
            self.pub.publish(msg)
            return
        cx, cy, cz = c

        x, y, z = col("x"), col("y"), col("z")
        r2 = (x - cx) ** 2 + (y - cy) ** 2
        dz = z - cz
        inside = (r2 <= self.radius ** 2) & (dz >= self.z_min) & (dz <= self.z_max)
        keep = ~inside

        self.stats[0] += keep.size
        self.stats[1] += int(inside.sum())

        idx = np.flatnonzero(keep)
        if idx.size == 0:
            out = PointCloud2()
            out.header = msg.header
            out.height = 1
            out.width = 0
            out.fields = msg.fields
            out.point_step = step
            out.row_step = 0
            self.pub.publish(out)
            return
        buf = arr[idx].tobytes()
        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = int(idx.size)
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = step
        out.row_step = int(idx.size) * step
        out.is_dense = True
        out.data = buf
        self.pub.publish(out)


def main():
    rclpy.init()
    node = SelfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
