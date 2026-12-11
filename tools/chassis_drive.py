#!/usr/bin/env python3
"""底盘驱动节点：速度继电器 + 可选「朝向跟路径」/「小陀螺自转」

架构（对应 docs/2026-12-11/lidar_mount 里的仿真假设）：
    fake_vel_transform ──/cmd_vel_raw──► 本节点 ──/cmd_vel──► 驱动
                                          │
                                          ├─ heading 模式：wz 让底盘 +x 跟随路径切线
                                          │   云台只需保持约 -90° 偏置（光轴 +Y 指向切线）
                                          └─ spin 模式：wz = 恒定自转（覆盖盲区）

为什么把 heading 放在这里而不是 MPPI 里：
  MPPI(wz_max=0) 不会主动对齐朝向；单独一个 heading 控制器最直接。
  代价是 MPPI 的模型以为 wz=0，实际在转 —— 只要转速不高（≤0.8 rad/s）偏差可接受。

参数：
  mode            : 'off' | 'heading' | 'spin'   （默认 off，纯透传）
  kp_heading      : 朝向 P 增益（默认 1.5）
  max_wz          : 朝向/自转输出限幅 rad/s（默认 0.8）
  spin_rate       : spin 模式的自转速率 rad/s（默认 0.4）
  heading_deadband: 朝向误差死区（默认 0.05 rad ≈ 3°）
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
import tf2_ros


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ChassisDrive(Node):
    def __init__(self):
        super().__init__('chassis_drive')
        self.declare_parameter('mode', 'off')
        self.declare_parameter('kp_heading', 1.5)
        self.declare_parameter('max_wz', 0.8)
        self.declare_parameter('spin_rate', 0.4)
        self.declare_parameter('spin_when_moving_only', True)
        self.declare_parameter('spin_move_threshold', 0.05)
        self.declare_parameter('heading_deadband', 0.05)
        self.declare_parameter('max_total_wz', 1.5)
        self.declare_parameter('input_timeout', 0.3)
        self.declare_parameter('world_hold', True)
        self.declare_parameter('lookahead', 0.12)
        self.declare_parameter('input_cmd_topic', '/cmd_vel_raw')
        self.declare_parameter('output_cmd_topic', '/cmd_vel')
        self.declare_parameter('path_topic', '/plan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.cmd = Twist()
        self.cmd_t = None
        self.cmd_world = None      # 世界系线速度（底盘旋转时保持不变）
        self.yaw_now = None
        self.path = None
        self.path_t = None
        self.wz_out = 0.0
        self.bad_input_logged = False

        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.create_timer(0.02, self.update_yaw)

        q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Twist, self.get_parameter('input_cmd_topic').value, self.on_cmd, q)
        self.create_subscription(
            Path, self.get_parameter('path_topic').value, self.on_path, 10)
        self.pub = self.create_publisher(
            Twist, self.get_parameter('output_cmd_topic').value, 20)
        self.create_timer(0.02, self.tick)
        self.get_logger().info('chassis_drive 启动（mode=%s）' % self.get_parameter('mode').value)

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_t = self.get_clock().now()
        # 把机体坐标系速度转成世界系保存：之后底盘无论怎么转，世界速度方向不变
        if self.yaw_now is None:
            self.cmd_world = None
        else:
            c, s_ = math.cos(self.yaw_now), math.sin(self.yaw_now)
            self.cmd_world = (msg.linear.x * c - msg.linear.y * s_,
                              msg.linear.x * s_ + msg.linear.y * c)

    def update_yaw(self):
        try:
            t = self.buf.lookup_transform(
                self.get_parameter('map_frame').value,
                self.get_parameter('base_frame').value, rclpy.time.Time())
            self.yaw_now = yaw_of(t.transform.rotation)
        except Exception:
            try:
                t = self.buf.lookup_transform('odom',
                    self.get_parameter('base_frame').value, rclpy.time.Time())
                self.yaw_now = yaw_of(t.transform.rotation)
            except Exception:
                pass

    def on_path(self, msg):
        if msg.poses:
            self.path = msg
            self.path_t = self.get_clock().now()

    def tangent(self, px, py):
        pts = [(p.pose.position.x, p.pose.position.y) for p in self.path.poses]
        if len(pts) < 2:
            return None
        i = min(range(len(pts)), key=lambda k: (pts[k][0] - px) ** 2 + (pts[k][1] - py) ** 2)
        la = float(self.get_parameter('lookahead').value)
        j, acc = i, 0.0
        while j + 1 < len(pts) and acc < la:
            acc += math.dist(pts[j], pts[j + 1])
            j += 1
        if j == i:
            return None
        return math.atan2(pts[j][1] - pts[i][1], pts[j][0] - pts[i][0])

    def heading_wz(self):
        """底盘 +x 跟随路径切线，返回 wz（rad/s）。"""
        if self.path is None or self.path_t is None:
            return 0.0
        if (self.get_clock().now() - self.path_t).nanoseconds * 1e-9 > 2.0:
            return 0.0
        try:
            t = self.buf.lookup_transform(
                self.get_parameter('map_frame').value,
                self.get_parameter('base_frame').value, rclpy.time.Time())
        except Exception:
            return 0.0
        p = t.transform.translation
        theta = self.tangent(p.x, p.y)
        if theta is None:
            return 0.0
        yaw = yaw_of(t.transform.rotation)
        err = wrap(theta - yaw)
        if abs(err) < float(self.get_parameter('heading_deadband').value):
            return 0.0
        limit = float(self.get_parameter('max_wz').value)
        return max(-limit, min(limit, float(self.get_parameter('kp_heading').value) * err))

    def tick(self):
        out = Twist()

        # 输入卫生检查：
        # 1) 上游超过 input_timeout 没消息就不能继续用旧值（实车出现过锁存一条
        #    异常 wz≈1.2 后节点一直发 1.5 rad/s，车被持续打转）
        # 2) 有限性/幅值校验，异常按 0
        fresh = (self.cmd_t is not None and
                 (self.get_clock().now() - self.cmd_t).nanoseconds * 1e-9
                 <= float(self.get_parameter('input_timeout').value))
        wx, wy = 0.0, 0.0
        wz_in = 0.0
        if fresh:
            wz_in = float(self.cmd.angular.z)
            # 世界系保持：用收到指令时的 yaw 把机体速度转成世界速度，再用当前 yaw
            # 转回机体系。底盘旋转（自转/朝向控制）就不会把世界速度方向带偏。
            if (bool(self.get_parameter('world_hold').value)
                    and self.cmd_world is not None and self.yaw_now is not None):
                wx, wy = self.cmd_world
            else:
                wx = float(self.cmd.linear.x)
                wy = float(self.cmd.linear.y)

        if self.yaw_now is not None and (wx or wy):
            c, s_ = math.cos(self.yaw_now), math.sin(self.yaw_now)
            out.linear.x = wx * c + wy * s_
            out.linear.y = -wx * s_ + wy * c
        else:
            out.linear.x = wx
            out.linear.y = wy

        if not math.isfinite(wz_in) or abs(wz_in) > 2.0:
            if not self.bad_input_logged:
                self.get_logger().error(
                    '上游 wz 异常(%.2f)，本轮按 0 处理' % wz_in)
                self.bad_input_logged = True
            wz_in = 0.0
        else:
            self.bad_input_logged = False

        mode = str(self.get_parameter('mode').value)
        wz = 0.0
        if mode == 'heading':
            wz = self.heading_wz()
        elif mode == 'spin':
            # 只在导航真的要走时才自转：
            # SLAM 初始化必须静止，否则 point_lio 在旋转中建图会糊掉（实测扇形拖影）
            moving = math.hypot(out.linear.x, out.linear.y) > float(
                self.get_parameter('spin_move_threshold').value)
            if moving or not bool(self.get_parameter('spin_when_moving_only').value):
                wz = float(self.get_parameter('spin_rate').value)

        total = wz_in + wz
        # 总输出硬限幅（自转 + 导航叠加后也不允许超过 max_total_wz）
        lim = float(self.get_parameter('max_total_wz').value)
        if not math.isfinite(total):
            total = 0.0
        total = max(-lim, min(lim, total))
        self.wz_out = total
        out.angular.z = total
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ChassisDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
