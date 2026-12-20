#!/usr/bin/env python3
"""本体点云过滤（Self-Filter）：剔除落在机器人本体圆柱内的点云。

为什么要做这一步
----------------
侧装雷达（420 mm，云台左侧）会扫到车体自身。原做法是抬高
`pointcloud_to_laserscan` 的全局 min_height 来躲开身体，但那会连带丢掉
低矮障碍物（围挡底座、地面杂物）。先按本体圆柱剔除车体点。

    圆柱：圆心 = base_footprint 在水平面的投影
          半径 R = 0.50 m
          高度 z ∈ [0.0, 1.0] m（相对地面，即 base_footprint 的 z）

圆柱外分别拟合 2 m 内地面与延伸至 3.2 m 的走廊地面。与地面高度差在噪声带内的矮物仍有漏检风险。

实现要点
--------
点云在 `odom` 帧，所以不搬点云（贵），而是把圆柱中心换算到点云帧
（查 TF odom -> base_footprint），再逐点判定。numpy 向量化，749 点级别开销可忽略。

参数
----
    ~robot_radius  (0.50)  圆柱半径
    ~filter_ground (True)  在平地测试场启用近场地面拟合，关闭后仅做本体过滤
    ~z_min/~z_max  (0.0/1.0)  相对地面的高度范围
    ~input_topic   (/registered_scan)
    ~output_topic  (/cloud_no_self)
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
import tf2_ros


def ground_mask(x, y, z):
    """Fit near-field floor in metres relative to the chassis. Fail closed."""
    r2 = x*x + y*y
    near = _fit_ground(x, y, z, r2, 2.)
    outer = (r2 > 2.**2) & (r2 <= 3.2**2) & (np.abs(z) < .025)
    if outer.any():
        # Extend support without changing the near-field plane or its masking.
        # Only the outer returns need classification here; refitting the near
        # candidates again wasted roughly half of the per-frame CPU budget.
        corridor = _fit_ground(x, y, z, r2, 3.2, only_mask=outer)
        near[outer] = corridor[outer]
    return near


def _fit_ground(x, y, z, r2, radius, only_mask=None):
    result = np.zeros(z.shape, dtype=bool)
    fit_idx = np.flatnonzero((r2 > .5**2) & (r2 <= radius**2) & (np.abs(z) < .025))
    if len(fit_idx) < 20:
        return result
    # Bound the fit and the neighbourhood search even on dense scans.
    sample = fit_idx[::max(1, (len(fit_idx)+255)//256)]
    xy = np.column_stack((x[sample], y[sample])).astype(float)
    # A single plane underestimates the floor near the scanner. Fit one
    # bounded radial term only when both near and far ranges are observed.
    radial = np.maximum(0., 1.15 - np.sqrt(r2[sample]))
    if (radial > .2).sum() < 8 or (radial == 0).sum() < 10:
        radial[:] = 0.
    design = np.column_stack((xy, np.ones(len(sample)), radial))
    heights = z[sample]
    support = np.ones(len(sample), dtype=bool)
    for _ in range(3):
        if support.sum() < max(20, .65 * len(sample)):
            return result
        plane = np.linalg.lstsq(design[support], heights[support], rcond=None)[0]
        if not 0. <= plane[3] <= .030:
            design[:, 3] = 0.
            plane = np.linalg.lstsq(design[support], heights[support], rcond=None)[0]
        support = np.abs(heights - design @ plane) <= .011
    if (support.sum() < max(20, .65 * len(sample)) or
            abs(np.median(heights[support])) > .012 or
            np.hypot(*plane[:2]) > .045 or abs(plane[2]) > .022):
        return result
    anchors = xy[support]
    if np.linalg.eigvalsh(np.cov(anchors.T))[0] < .015:
        return result
    ax = anchors[:, 0]
    ay = anchors[:, 1]
    if only_mask is None:
        target_idx = fit_idx
    else:
        target_idx = fit_idx[only_mask[fit_idx]]
    if len(target_idx) == 0:
        return result
    for start in range(0, len(target_idx), 256):
        idx = target_idx[start:start+256]
        nearby = ((x[idx, None] - ax)**2 + (y[idx, None] - ay)**2 <= .40**2)
        residual = z[idx] - (plane[0]*x[idx] + plane[1]*y[idx] + plane[2] +
                             plane[3]*np.maximum(0., 1.15 - np.sqrt(r2[idx])))
        result[idx] = (nearby.sum(axis=1) >= 3) & (np.abs(residual) <= .014)
    # Preserve the upper return on a step even if it fits the noisy floor.
    # Check all neighbours, including those just outside the fit band.
    low = np.flatnonzero((r2 <= (radius+.1)**2) & (np.abs(z) < .06))
    if len(low) > 1024:
        return np.zeros_like(result)
    possible = np.flatnonzero(result)
    if len(possible) == 0:
        return result
    lx = x[low]
    ly = y[low]
    lz = z[low]
    for start in range(0, len(possible), 128):
        idx = possible[start:start+128]
        close = ((x[idx, None] - lx)**2 + (y[idx, None] - ly)**2 <= .045**2)
        upper = (z[idx, None] - lz) >= .009
        # A compact top can occlude the floor completely and bias the fit.
        # Keep dense patches even without a lower return at the same xy.
        result[idx] &= close.sum(axis=1) < 3
        result[idx] &= ~np.any(close & upper, axis=1)
    return result

class SelfFilter(Node):
    def __init__(self):
        super().__init__("pointcloud_self_filter")
        self.declare_parameter("input_topic", "/registered_scan")
        self.declare_parameter("output_topic", "/cloud_no_self")
        self.declare_parameter("robot_radius", 0.50)
        self.declare_parameter("filter_ground", True)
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
        self.startup_wait = 0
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
            # SLAM can retain its first scan until the chassis moves. Never
            # seed it with raw returns while the mounting TF is unavailable.
            self.get_logger().warning("Missing chassis TF, skipping scan", throttle_duration_sec=2.)
            return
        cx, cy, cz = c

        x, y, z = col("x"), col("y"), col("z")
        r2 = (x - cx) ** 2 + (y - cy) ** 2
        dz = z - cz
        inside = (r2 <= self.radius ** 2) & (dz >= self.z_min) & (dz <= self.z_max)
        keep = ~inside
        if self.get_parameter("filter_ground").value:
            ground = ground_mask(x-cx, y-cy, dz)
            # SLAM keeps its first scan while stationary. If enough near-floor
            # points exist but none can be classified, wait for a better seed.
            # Bound the delay to five input frames. Never clear uncertain points.
            if self.startup_wait < 5 and not ground[r2 <= 2.**2].any():
                candidates = (r2 > .5**2) & (r2 <= 2.**2) & (np.abs(dz) < .025)
                if np.count_nonzero(candidates) >= 20:
                    self.startup_wait += 1
                    self.get_logger().warning("Unconfirmed initial floor, deferring SLAM scan")
                    return
            keep &= ~ground
        self.startup_wait = 5

        self.stats[0] += keep.size
        self.stats[1] += int((~keep).sum())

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
    from nav_sensor_spin import run_sensor

    try:
        run_sensor(SelfFilter)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
