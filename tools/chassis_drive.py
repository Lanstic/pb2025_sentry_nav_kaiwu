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
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
import tf2_ros


def fresh_samples(now_ns, now_mono, timeout, samples):
    """Fail closed when any required stream is missing or older than timeout.

    samples are (monotonic receive time, source header stamp nanoseconds).
    Both receive age and source-stamp age must be within [0, timeout]; a small
    future clock allowance matches the health monitor's -10 ms tolerance.
    """
    if timeout <= 0:
        return True
    for received, stamp in samples:
        if received is None or stamp is None:
            return False
        rx_age = now_mono - received
        stamp_age = (now_ns - stamp) * 1e-9
        if not (0. <= rx_age <= timeout and -0.01 <= stamp_age <= timeout):
            return False
    return True


def limit_xy(x, y, max_speed, scale):
    """Limit planar norm in m/s, then convert once to command units."""
    speed = math.hypot(x, y)
    if not (math.isfinite(speed) and math.isfinite(max_speed) and max_speed > 0
            and 0 < scale <= 1 and speed > 0):
        return 0., 0.
    k = scale * min(1., max_speed / speed)
    return x * k, y * k


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _param(self, name):
    cache = getattr(self, '_param_cache', None)
    if cache is not None and name in cache:
        return cache[name]
    # Unit tests exercise the methods with a lightweight stub node.
    return self.get_parameter(name).value


class ChassisDrive(Node):
    def __init__(self):
        super().__init__('chassis_drive')
        self.declare_parameter('mode', 'off')
        self.declare_parameter('kp_heading', 1.5)
        self.declare_parameter('max_wz', 0.8)
        self.declare_parameter('spin_rate', 0.4)
        self.declare_parameter('spin_when_moving_only', True)
        self.declare_parameter('spin_move_threshold', 0.05)
        # 抗抖动：自转启动/停止都加迟滞，并对输出做斜率限制
        self.declare_parameter('spin_start_delay', 0.30)
        self.declare_parameter('spin_stop_delay', 1.00)
        self.declare_parameter('spin_slew_rate', 1.5)
        self.declare_parameter('heading_deadband', 0.05)
        self.declare_parameter('max_total_wz', 1.5)
        # 线速度硬限幅：MPPI 的 vx/vy 各自的限值可合成 sqrt(2) 倍，实车出现 |v|≈1.0 越界
        self.declare_parameter('max_linear_speed', 0.70)
        self.declare_parameter('linear_command_scale', 1.0)
        self.declare_parameter('input_timeout', 0.3)
        # 可选数据新鲜度硬门限（秒）：同时校验 /odometry 与关节遥测的接收年龄
        # 和消息头年龄，超龄立即零输出并清除自转锁存。默认 0 关闭以保持既有
        # 实车停车行为；仿真候选值为 0.125，实车启用前需核对时钟与抖动。
        self.declare_parameter('freshness_timeout', 0.0)
        self.declare_parameter('odom_topic', '/odometry')
        self.freshness_timeout = max(
            0.0, float(self.get_parameter('freshness_timeout').value))
        self._mono = time.monotonic
        # fake_vel_transform 已经按关节角补偿了自转；继电器再做一次会双重补偿，
        # 实测 C 模式下会导致轨迹画圈（绕行比 6.97 -> 1.10）
        self.declare_parameter('world_hold', False)
        self.declare_parameter('lookahead', 0.12)
        self.declare_parameter('input_cmd_topic', '/cmd_vel_raw')
        self.declare_parameter('output_cmd_topic', '/cmd_vel')
        self.declare_parameter('path_topic', '/plan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        # 底盘 yaw 直接由关节消息算：chassis = gimbal_yaw_joint(IMU) - gimbal_yaw_odom_joint(编码器)
        # 好处：50 Hz、无 TF 延迟（TF 在本机常滞后 150~300 ms），且与固件内部定义一致
        self.declare_parameter('joint_topic', '/serial/gimbal_joint_state')
        self.declare_parameter('use_joint_yaw', True)
        # 下位机 fix/chassis-motion-telemetry (ad96f5a) 已关闭 USB 速度二次旋转
        # (CHASSIS_USB_FRAME_ROTATE=0)，要求上位机给出车体系速度。fake_vel_transform
        # 将 Nav2 的底盘系指令 R(-q) 转到 robot_base_frame(云台系)，本继电器在这里
        # 用同一相对关节角 R(+q) 还原到车体系后再下发，避免云台独立转动时方向偏转。
        self.declare_parameter('compensate_gimbal_frame', True)
        self.compensate_gimbal_frame = bool(
            self.get_parameter('compensate_gimbal_frame').value)

        self.cmd = Twist()
        self.joint_rel = None
        self.joint_rx_t = None
        self.joint_stamp_ns = None
        self.odom_rx_t = None
        self.odom_stamp_ns = None
        self.cmd_t = None
        self.cmd_world = None      # 世界系线速度（底盘旋转时保持不变）
        self.yaw_now = None
        self.yaw_from_joint = False
        self.path = None
        self.path_t = None
        self.wz_out = 0.0
        self.bad_input_logged = False
        self.spin_latch = False
        self.spin_t = None          # 本轮 moving/still 起始时间
        self.wz_spin = 0.0          # 斜率限制后的自转输出
        self.tick_t = None
        self._joint_idx = None
        # Cache launch-fixed parameters: tick() runs at 50 Hz and on_joint at
        # telemetry rate; repeated get_parameter() locks are measurable CPU.
        p = self.get_parameter
        self._param_cache = {
            'mode': str(p('mode').value),
            'kp_heading': float(p('kp_heading').value),
            'max_wz': float(p('max_wz').value),
            'spin_rate': float(p('spin_rate').value),
            'spin_when_moving_only': bool(p('spin_when_moving_only').value),
            'spin_move_threshold': float(p('spin_move_threshold').value),
            'spin_start_delay': float(p('spin_start_delay').value),
            'spin_stop_delay': float(p('spin_stop_delay').value),
            'spin_slew_rate': float(p('spin_slew_rate').value),
            'heading_deadband': float(p('heading_deadband').value),
            'max_total_wz': float(p('max_total_wz').value),
            'max_linear_speed': float(p('max_linear_speed').value),
            'linear_command_scale': float(p('linear_command_scale').value),
            'input_timeout': float(p('input_timeout').value),
            'world_hold': bool(p('world_hold').value),
            'lookahead': float(p('lookahead').value),
            'map_frame': str(p('map_frame').value),
            'base_frame': str(p('base_frame').value),
            'use_joint_yaw': bool(p('use_joint_yaw').value),
        }
        self.buf = None
        self.listener = None
        if not self._param_cache['use_joint_yaw'] or self._param_cache['mode'] == 'heading':
            self.buf = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buf, self)
            if not self._param_cache['use_joint_yaw']:
                self.create_timer(0.02, self.update_yaw)
        from sensor_msgs.msg import JointState
        self.create_subscription(
            JointState, p('joint_topic').value, self.on_joint, 50)

        q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Odometry, p('odom_topic').value, self.on_odom, q)
        self.create_subscription(
            Twist, p('input_cmd_topic').value, self.on_cmd, q)
        self.create_subscription(
            Path, p('path_topic').value, self.on_path, 10)
        self.pub = self.create_publisher(
            Twist, p('output_cmd_topic').value, 20)
        self.create_timer(0.02, self.tick)
        self.get_logger().info('chassis_drive 启动（mode=%s）' % self._param_cache['mode'])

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

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if not (math.isfinite(p.x) and math.isfinite(p.y)):
            self.odom_rx_t = None
            self.odom_stamp_ns = None
            return
        stamp = msg.header.stamp
        self.odom_stamp_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
        self.odom_rx_t = self._mono()

    def on_joint(self, msg):
        idx = getattr(self, '_joint_idx', None)
        if idx is None:
            try:
                idx = (msg.name.index('gimbal_yaw_joint'),
                       msg.name.index('gimbal_yaw_odom_joint'))
            except (AttributeError, ValueError):
                self.joint_rx_t = self.joint_stamp_ns = None
                return
            self._joint_idx = idx
        try:
            ins = msg.position[idx[0]]
            rel = msg.position[idx[1]]
        except (IndexError, TypeError):
            self._joint_idx = None
            self.joint_rx_t = self.joint_stamp_ns = None
            return
        valid = math.isfinite(ins) and math.isfinite(rel)
        if valid:
            stamp = msg.header.stamp
            self.joint_stamp_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
            mono = getattr(self, '_mono', time.monotonic)
            self.joint_rx_t = mono()
        else:
            self.joint_rx_t = self.joint_stamp_ns = None
        if not bool(_param(self, 'use_joint_yaw')) or not valid:
            return
        self.yaw_now = wrap(ins - rel)
        self.joint_rel = float(rel)
        self.yaw_from_joint = True

    def update_yaw(self):
        if self.yaw_from_joint or self.buf is None:
            return
        try:
            t = self.buf.lookup_transform(
                _param(self, 'map_frame'), _param(self, 'base_frame'), rclpy.time.Time())
            self.yaw_now = yaw_of(t.transform.rotation)
        except Exception:
            try:
                t = self.buf.lookup_transform('odom',
                    _param(self, 'base_frame'), rclpy.time.Time())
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
        la = float(_param(self, 'lookahead'))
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
                _param(self, 'map_frame'), _param(self, 'base_frame'), rclpy.time.Time())
        except Exception:
            return 0.0
        p = t.transform.translation
        theta = self.tangent(p.x, p.y)
        if theta is None:
            return 0.0
        yaw = yaw_of(t.transform.rotation)
        err = wrap(theta - yaw)
        if abs(err) < float(_param(self, 'heading_deadband')):
            return 0.0
        limit = float(_param(self, 'max_wz'))
        return max(-limit, min(limit, float(_param(self, 'kp_heading')) * err))

    def tick(self):
        out = Twist()

        # 输入卫生检查：
        # 1) 上游超过 input_timeout 没消息就不能继续用旧值（实车出现过锁存一条
        #    异常 wz≈1.2 后节点一直发 1.5 rad/s，车被持续打转）
        # 2) 有限性/幅值校验，异常按 0
        age = ((self.get_clock().now() - self.cmd_t).nanoseconds * 1e-9
               if self.cmd_t is not None else -1.)
        if not 0. <= age <= float(_param(self, 'input_timeout')):
            # A timeout or clock rollback overrides the spin latch and heading loop.
            self.spin_latch = False
            self.tick_t = self.spin_t = None
            self.wz_out = self.wz_spin = 0.
            self.cmd_t = None
            self.pub.publish(out)
            return
        fresh_timeout = float(getattr(self, 'freshness_timeout', 0.0))
        if fresh_timeout > 0:
            mono = self._mono() if hasattr(self, '_mono') else time.monotonic()
            now_ns = self.get_clock().now().nanoseconds
            samples = ((getattr(self, 'odom_rx_t', None),
                        getattr(self, 'odom_stamp_ns', None)),
                       (getattr(self, 'joint_rx_t', None),
                        getattr(self, 'joint_stamp_ns', None)))
            if not fresh_samples(now_ns, mono, fresh_timeout, samples):
                # Fail closed: stale odometry/joint data also clears the spin
                # latch immediately instead of coasting on an old command.
                self.spin_latch = False
                self.tick_t = self.spin_t = None
                self.wz_out = self.wz_spin = 0.
                self.cmd_t = None
                self.pub.publish(out)
                return
        wz_in = float(self.cmd.angular.z)
        # 只对已转换到世界系的缓存指令执行逆旋转。
        # 上游输入已在底盘系，关闭保持或缺少配对航向时直接使用原向量。
        if (bool(_param(self, 'world_hold'))
                and self.cmd_world is not None and self.yaw_now is not None):
            wx, wy = self.cmd_world
            c, s_ = math.cos(self.yaw_now), math.sin(self.yaw_now)
            out.linear.x = wx * c + wy * s_
            out.linear.y = -wx * s_ + wy * c
        else:
            vx_in = float(self.cmd.linear.x)
            vy_in = float(self.cmd.linear.y)
            rel = getattr(self, 'joint_rel', None)
            if (bool(getattr(self, 'compensate_gimbal_frame', False))
                    and rel is not None and math.isfinite(rel)):
                c, s_ = math.cos(rel), math.sin(rel)
                vx_in, vy_in = vx_in * c - vy_in * s_, vx_in * s_ + vy_in * c
            out.linear.x = vx_in
            out.linear.y = vy_in

        if not math.isfinite(wz_in) or abs(wz_in) > 2.0:
            if not self.bad_input_logged:
                self.get_logger().error(
                    '上游 wz 异常(%.2f)，本轮按 0 处理' % wz_in)
                self.bad_input_logged = True
            wz_in = 0.0
        else:
            self.bad_input_logged = False

        mode = str(_param(self, 'mode'))
        wz = 0.0
        if mode == 'heading':
            wz = self.heading_wz()
        elif mode == 'spin':
            # 只在导航真的要走时才自转；但必须抗抖动：
            # 无 TF / 规划失败时控制器输出会在 0 与非零间高频跳变，
            # 直接跟随会让底盘自转变成方波 -> 实车表现为"抽搐"。
            now_t = time.time()
            dt = 0.02 if self.tick_t is None else min(max(now_t - self.tick_t, 0.0), 0.1)
            self.tick_t = now_t
            moving = math.hypot(out.linear.x, out.linear.y) > float(
                _param(self, 'spin_move_threshold'))
            if not bool(_param(self, 'spin_when_moving_only')):
                self.spin_latch = True
            else:
                if moving:
                    if self.spin_t is None or not self.spin_latch:
                        if self.spin_t is None:
                            self.spin_t = now_t
                        if now_t - self.spin_t >= float(_param(self, 'spin_start_delay')):
                            self.spin_latch = True
                            self.spin_t = now_t
                            self.get_logger().info('spin latch ON')
                else:
                    if self.spin_latch:
                        if self.spin_t is None:
                            self.spin_t = now_t
                        if now_t - self.spin_t >= float(_param(self, 'spin_stop_delay')):
                            self.spin_latch = False
                            self.spin_t = now_t
                            self.get_logger().info('spin latch OFF')
                    else:
                        self.spin_t = None
            target = float(_param(self, 'spin_rate')) if self.spin_latch else 0.0
            slew = float(_param(self, 'spin_slew_rate')) * dt
            self.wz_spin += max(-slew, min(slew, target - self.wz_spin))
            wz = self.wz_spin

        total = wz_in + wz
        # 总输出硬限幅（自转 + 导航叠加后也不允许超过 max_total_wz）
        lim = float(_param(self, 'max_total_wz'))
        if not math.isfinite(total):
            total = 0.0
        total = max(-lim, min(lim, total))
        self.wz_out = total
        # 线速度合成硬限幅
        out.linear.x, out.linear.y = limit_xy(
            out.linear.x, out.linear.y,
            float(_param(self, 'max_linear_speed')),
            float(_param(self, 'linear_command_scale')))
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
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
