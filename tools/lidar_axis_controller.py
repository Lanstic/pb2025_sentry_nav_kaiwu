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
        self.declare_parameter('target_mode', 'tangent')   # tangent: 跟路径切线 / goal: 指向终点
        self.declare_parameter('goal_hold_radius', 0.5)
        # 安全: 遥控器一有操作就让位，避免软件云台指令顶掉 RC（固件 300ms 超时后回落 RC）
        self.declare_parameter('pause_on_joy', True)
        self.declare_parameter('joy_release_sec', 5.0)   # 距终点小于此半径时方向无意义，锁住云台
        self.declare_parameter('lookahead', 0.12)
        self.declare_parameter('filter_tau', 0.10)
        self.declare_parameter('ff', 0.65)
        self.declare_parameter('kp', 5.0)
        self.declare_parameter('kd', 0.35)   # 角速度阻尼；全链路单变量扫描未统一收敛，保留原默认值
        self.declare_parameter('damping_source', 'joint')  # joint: 相对关节角速度 / axis: 光轴绝对角速度
        self.declare_parameter('max_rate', 2.0)
        self.declare_parameter('center_rate', 0.6)
        self.declare_parameter('preaim_hold', 20.0)      # idle 时回正的最大角速度
        self.declare_parameter('center_enabled', True)  # idle 时是否自动回正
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
        self.joint_rate = 0.0
        self.joint_t = None
        self.axis_rate = 0.0
        self.imu_t = None
        self.pitch = 0.3
        self.joint_cmd = None
        self.ref = None
        self.last_t = None
        self.new_path = False
        self.last_theta = None
        self.last_theta_t = None
        self.goal_xy = None
        self.joy_t = None

        self.create_subscription(Path, self.get_parameter('path_topic').value, self.on_path, 10)
        from geometry_msgs.msg import PoseStamped
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        from sensor_msgs.msg import Joy
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(JointState, '/serial/gimbal_joint_state', self.on_joint, 50)
        self.pub = self.create_publisher(JointState, '/cmd_gimbal_joint', 10)
        self.create_timer(0.02, self.tick)
        self.create_timer(2.0, self.report)
        self.get_logger().info('lidar_axis_controller 启动')

    def on_path(self, msg):
        if msg.poses:
            # 新路径（航点切换/重规划）到达时打标记，用于预瞄
            if self.path is None or len(msg.poses) != len(self.path.poses):
                self.new_path = True
            self.path = msg
            self.path_t = self.get_clock().now()

    def on_joy(self, msg):
        # 任何按键或摇杆动作都视为操作者在接管
        active = any(bool(b) for b in msg.buttons) or any(abs(float(a)) > 0.1 for a in msg.axes)
        if active:
            self.joy_t = self.get_clock().now()

    def on_goal(self, msg):
        g = getattr(msg, 'pose', None)
        if g is None:
            return
        self.goal_xy = (g.position.x, g.position.y)

    def on_joint(self, msg):
        j = dict(zip(msg.name, msg.position))
        now = self.get_clock().now()
        if 'gimbal_yaw_joint' in j:
            new = j['gimbal_yaw_joint']
            if self.imu_yaw is not None and self.imu_t is not None:
                dt = (now - self.imu_t).nanoseconds * 1e-9
                if dt > 1e-4:
                    inst = wrap(new - self.imu_yaw) / dt
                    self.axis_rate += (inst - self.axis_rate) * 0.3
            self.imu_yaw = new
            self.imu_t = now
        if 'gimbal_yaw_odom_joint' in j:
            new = j['gimbal_yaw_odom_joint']
            if self.joint_angle is not None and self.joint_t is not None:
                dt = (now - self.joint_t).nanoseconds * 1e-9
                if dt > 1e-4:
                    inst = wrap(new - self.joint_angle) / dt
                    self.joint_rate += (inst - self.joint_rate) * 0.3   # 低通
            self.joint_angle = new
            self.joint_t = now
        if 'gimbal_pitch_joint' in j:
            self.pitch = j['gimbal_pitch_joint']

    def tf_yaw(self, frame):
        # 必须与 /plan 同系（map），否则切线与姿态不在同一坐标系
        target = self.get_parameter('map_frame').value
        t = self.buf.lookup_transform(target, frame, rclpy.time.Time())
        return yaw_of(t.transform.rotation), t.transform.translation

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
        # 遥控器接管期间完全静默：不发布云台指令，让固件 300ms 超时后回落 RC 控制。
        # 这是安全兜底——操作者一动遥控器，软件就不能再顶掉他。
        try:
            if (bool(self.get_parameter('pause_on_joy').value)
                    and self.joy_t is not None
                    and (now - self.joy_t).nanoseconds * 1e-9
                    < float(self.get_parameter('joy_release_sec').value)):
                return
        except Exception:
            pass

        # 光轴世界朝向 = 底盘世界 yaw + 云台编码器关节角 + 90°
        # （front_mid360 的静态 TF 时间戳过旧，tf2 查不到，改用这个可靠组合）
        try:
            base_yaw, pos = self.tf_yaw(self.get_parameter('base_frame').value)
        except Exception:
            return
        if self.joint_angle is None:
            return
        axis = wrap(base_yaw + self.joint_angle + math.pi / 2.0)
        axis = wrap(base_yaw + self.joint_angle + math.pi / 2.0)
        stale = (self.path is None) or ((now - self.path_t).nanoseconds * 1e-9 > 3.0)
        theta = None
        if str(self.get_parameter('target_mode').value) == 'goal' and self.goal_xy is not None:
            # 指向终点：终点固定 -> 参考方向变化慢 -> 云台几乎不动，对 LIO 干扰最小
            gdist = math.hypot(self.goal_xy[0] - pos.x, self.goal_xy[1] - pos.y)
            if gdist > float(self.get_parameter('goal_hold_radius').value):
                theta = math.atan2(self.goal_xy[1] - pos.y, self.goal_xy[0] - pos.x)
            # 距终点过近时方向无意义 -> theta 保持 None，走下面的"锁住绝对角"分支
        if theta is None and not stale:
            theta = self.tangent(pos.x, pos.y)
        kd = float(self.get_parameter('kd').value)
        if theta is None:
            # goal 模式下没有目标：保持当前绝对角，不要来回找（实测预对齐 P 环会振荡±20°）
            if str(self.get_parameter('target_mode').value) == 'goal':
                if self.joint_cmd is None:
                    self.joint_cmd = self.imu_yaw if self.imu_yaw is not None else 0.0
                g = JointState()
                g.name = ['gimbal_pitch_joint', 'gimbal_yaw_joint']
                g.position = [self.pitch, self.joint_cmd]
                self.pub.publish(g)
                return
            # tangent 模式空闲：慢速回正到「正对车头」(joint = 0)
            if not bool(self.get_parameter('center_enabled').value):
                return
            if self.joint_cmd is None:
                self.joint_cmd = self.imu_yaw if self.imu_yaw is not None else 0.0
            dt = 0.02 if self.last_t is None else max(1e-3, (now - self.last_t).nanoseconds * 1e-9)
            self.last_t = now
            lim = float(self.get_parameter('center_rate').value)
            fresh_theta = (self.last_theta is not None and self.last_theta_t is not None and
                           (now - self.last_theta_t).nanoseconds * 1e-9
                           <= float(self.get_parameter('preaim_hold').value))
            if fresh_theta:
                # 预瞄：优先把光轴摆到「上一段路径切线」，这样下一段起步就基本对齐
                rate = max(-lim, min(lim, 2.0 * wrap(self.last_theta - axis) - kd * self.joint_rate))
            else:
                # 没有可用切线时才回正到正对车头（joint=0）
                joint_now = wrap(axis - base_yaw - math.pi / 2.0)
                rate = max(-lim, min(lim, -3.0 * joint_now - kd * self.joint_rate))
            self.joint_cmd = wrap(self.joint_cmd + rate * dt)
            self.ref = None
            g = JointState()
            g.name = ['gimbal_pitch_joint', 'gimbal_yaw_joint']
            g.position = [self.pitch, self.joint_cmd]
            self.pub.publish(g)
            return

        dt = 0.02 if self.last_t is None else max(1e-3, (now - self.last_t).nanoseconds * 1e-9)
        self.last_t = now
        tau = float(self.get_parameter('filter_tau').value)
        if self.ref is None or self.new_path:
            # 预瞄：新路径一到达就把参考设成当前切线，让云台以最大速率提前转过去
            self.ref = theta
            self.new_path = False
            omega_ref = 0.0
        else:
            step = wrap(theta - self.ref) * (1.0 - math.exp(-dt / tau)) if tau > 0 else wrap(theta - self.ref)
            self.ref = wrap(self.ref + step)
            omega_ref = step / dt

        if self.joint_cmd is None:
            self.joint_cmd = self.imu_yaw if self.imu_yaw is not None else 0.0

        self.last_theta = theta
        self.last_theta_t = now
        err = wrap(self.ref - axis)
        max_rate = float(self.get_parameter('max_rate').value)
        damping = (self.axis_rate
                   if str(self.get_parameter('damping_source').value) == 'axis'
                   else self.joint_rate)
        rate = (float(self.get_parameter('kp').value) * err
                + float(self.get_parameter('ff').value) * omega_ref
                - kd * damping)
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
