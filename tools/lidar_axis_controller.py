#!/usr/bin/env python3
"""让雷达光轴（= 云台 +Y 方向）跟踪规划路径切线。
执行机构是云台（GYRO 绝对角，固件 cdc3a3a 起 cmd_gimbal_joint.yaw 即绝对角），
转云台不影响底盘路径。

控制律来自 GPT 的离线仿真 (lidar_mount_closed_loop.py):
    ref  <- 一阶滤波切线 (tau=0.10s, lookahead=0.12m)
    rate = kp*err + ff*omega_ref
    joint_cmd += rate*dt
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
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


class LidarAxisController(Node):
    def __init__(self):
        super().__init__('lidar_axis_controller')
        self.declare_parameter('enabled', False)
        self.declare_parameter('lookahead', 0.12)
        self.declare_parameter('filter_tau', 0.10)
        self.declare_parameter('ff', 0.65)
        self.declare_parameter('kp', 5.0)
        self.declare_parameter('max_rate', 2.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('lidar_frame', 'front_mid360')
        self.declare_parameter('path_topic', '/plan')

        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.path = None
        self.path_t = None
        self.imu_yaw = None
        self.joint_angle = None
        self.pitch = 0.3
        self.joint_cmd = None
        self.ref = None
        self.last_t = None

        self.create_subscription(Path, self.get_parameter('path_topic').value, self.on_path, 10)
        self.create_subscription(JointState, '/serial/gimbal_joint_state', self.on_joint, 50)
        self.pub = self.create_publisher(JointState, '/cmd_gimbal_joint', 10)
        self.create_timer(0.02, self.tick)
        self.create_timer(2.0, self.report)
        self.get_logger().info('lidar_axis_controller 启动')

    def on_path(self, msg):
        if msg.poses:
            self.path = msg
            self.path_t = self.get_clock().now()

    def on_joint(self, msg):
        j = dict(zip(msg.name, msg.position))
        if 'gimbal_yaw_joint' in j:
            self.imu_yaw = j['gimbal_yaw_joint']
        if 'gimbal_yaw_odom_joint' in j:
            self.joint_angle = j['gimbal_yaw_odom_joint']
        if 'gimbal_pitch_joint' in j:
            self.pitch = j['gimbal_pitch_joint']

    def tf_yaw(self, frame):
        # map 帧的静态 TF 对新节点可能不可达（late-joiner QoS），退回 odom
        for target in (self.get_parameter('map_frame').value, 'odom'):
            try:
                t = self.buf.lookup_transform(target, frame, rclpy.time.Time())
                return yaw_of(t.transform.rotation), t.transform.translation
            except Exception:
                continue
        raise RuntimeError('no tf')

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

    def report(self):
        if not bool(self.get_parameter('enabled').value):
            return
        try:
            base_yaw, _ = self.tf_yaw(self.get_parameter('base_frame').value)
            axis = wrap(base_yaw + (self.joint_angle or 0.0) + math.pi / 2.0)
            self.get_logger().info(
                'ref=%+.1f° axis=%+.1f° err=%+.1f° cmd=%+.2f rad' % (
                    math.degrees(self.ref or 0.0), math.degrees(axis),
                    math.degrees(wrap((self.ref or 0.0) - axis)), self.joint_cmd or 0.0))
        except Exception:
            pass

    def tick(self):
        now = self.get_clock().now()
        try:
            enabled = bool(self.get_parameter('enabled').value)
        except Exception:
            enabled = False
        if not enabled:
            return

        # 光轴世界朝向 = 底盘世界 yaw + 云台编码器关节角 + 90°
        # （front_mid360 的静态 TF 时间戳过旧，tf2 查不到，改用这个可靠组合）
        try:
            base_yaw, pos = self.tf_yaw(self.get_parameter('base_frame').value)
        except Exception:
            return
        if self.joint_angle is None:
            return
        axis = wrap(base_yaw + self.joint_angle + math.pi / 2.0)
        if self.path is None or (now - self.path_t).nanoseconds * 1e-9 > 3.0:
            return
        theta = self.tangent(pos.x, pos.y)
        if theta is None:
            return

        dt = 0.02 if self.last_t is None else max(1e-3, (now - self.last_t).nanoseconds * 1e-9)
        self.last_t = now
        tau = float(self.get_parameter('filter_tau').value)
        if self.ref is None:
            self.ref = theta
            omega_ref = 0.0
        else:
            step = wrap(theta - self.ref) * (1.0 - math.exp(-dt / tau)) if tau > 0 else wrap(theta - self.ref)
            self.ref = wrap(self.ref + step)
            omega_ref = step / dt

        if self.joint_cmd is None:
            self.joint_cmd = self.imu_yaw if self.imu_yaw is not None else 0.0

        err = wrap(self.ref - axis)
        max_rate = float(self.get_parameter('max_rate').value)
        rate = float(self.get_parameter('kp').value) * err + float(self.get_parameter('ff').value) * omega_ref
        rate = max(-max_rate, min(max_rate, rate))
        self.joint_cmd = wrap(self.joint_cmd + rate * dt)

        g = JointState()
        g.name = ['gimbal_pitch_joint', 'gimbal_yaw_joint']
        g.position = [self.pitch, self.joint_cmd]
        self.pub.publish(g)


def main():
    rclpy.init()
    node = LidarAxisController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
