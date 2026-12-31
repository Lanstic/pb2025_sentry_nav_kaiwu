#!/usr/bin/env python3
"""PXN P5 (Xinput) 无线手柄手动遥控 —— 底盘 / 云台 / 小陀螺。

手柄布局（Xbox/xpad，joy_node 的轴与按键编号）：

  按住 LB (按键 4)      手动接管（使能/死人开关）。松开即停并交还导航链路。
  左摇杆 (轴 1 前后/0 左右)  底盘平移；推前 = 沿云台当前朝向，左右横移。
  按住 RB (按键 5)      高速档（平移/自转速度乘倍率）
  十字键左右 (轴 6)     底盘自转（wz），仅在小陀螺关闭时生效
  右摇杆 X (轴 3)       云台 yaw（左推正 / 右推负）
  右摇杆 Y (轴 4)       云台 pitch（上推抬头 / 下压低头）
  X (按键 2) 按住       云台 pitch 上抬（键位，可与右摇杆叠加）
  B (按键 1) 按住       云台 pitch 下压（键位）
  A (按键 0)            切换小陀螺 3 rad/s（tracking==2）开/关
  Y (按键 3)            切换小陀螺 8 rad/s（tracking==4）开/关
  不发布任何发射指令。

输出：
  /cmd_vel_manual    geometry_msgs/Twist
                      linear.x, linear.y, angular.z 为速度；linear.z 为使能标志：
                      1.0=手动接管中，0.0=已释放（由 cmd_vel_manual_mux 消费）。
  /cmd_gimbal_joint  sensor_msgs/JointState
                      名称 gimbal_pitch_joint / gimbal_yaw_joint，值为 IMU 世界系
                      绝对角（与固件 main 分支的 USB 云台接口一致）。
  /spin_mode_request std_msgs/UInt8（0/2/4），由 nav_spin_request 转发到固件。

安全语义：
  * LB 松开 -> 立即发零速 + 释放标志，并停止云台/小陀螺请求。
  * 手柄断联（超过 joy_timeout 无 /joy）-> 保持接管锁存并持续发零速，
    不自动恢复导航；手柄恢复后需松开 LB 才会退出（或按住 LB 重新开始）。
  * 云台反馈丢失（/serial/gimbal_joint_state 超时）-> 本次循环零速、不更新云台。
  * 速度限幅在节点内做一次，继电器还会再按 start_nav 的限速参数处理。
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import UInt8 as StdUInt8


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class JoyTeleop(Node):
    def __init__(self):
        super().__init__('joy_teleop')

        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('joint_topic', '/serial/gimbal_joint_state')
        self.declare_parameter('manual_cmd_topic', '/cmd_vel_manual')
        self.declare_parameter('gimbal_cmd_topic', '/cmd_gimbal_joint')
        self.declare_parameter('spin_request_topic', '/spin_mode_request')
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('joy_timeout', 0.25)
        self.declare_parameter('joint_timeout', 0.35)
        self.declare_parameter('deadzone', 0.08)

        # Xbox/xpad 布局（P5 在 PC 接收器 + Xinput 档位下显示为 Xbox 360 手柄）
        self.declare_parameter('enable_button', 4)       # LB
        self.declare_parameter('turbo_button', 5)        # RB
        self.declare_parameter('button_spin_normal', 0)  # A
        self.declare_parameter('button_spin_high', 3)    # Y
        self.declare_parameter('button_pitch_up', 2)     # X
        self.declare_parameter('button_pitch_down', 1)   # B
        self.declare_parameter('axis_linear_x', 1)       # 左摇杆上下
        self.declare_parameter('axis_linear_y', 0)       # 左摇杆左右
        self.declare_parameter('axis_chassis_yaw', 6)    # 十字键左右
        self.declare_parameter('axis_gimbal_yaw', 3)     # 右摇杆左右
        self.declare_parameter('axis_gimbal_pitch', 4)   # 右摇杆上下

        # 速度参数（继电器还会乘 start_nav 的 linear_command_scale=0.70）
        self.declare_parameter('linear_speed', 0.8)          # m/s，正常档
        self.declare_parameter('linear_speed_turbo', 1.6)    # m/s，按住 RB
        self.declare_parameter('yaw_rate', 1.0)              # rad/s 底盘自转
        self.declare_parameter('yaw_rate_turbo', 1.5)
        self.declare_parameter('gimbal_yaw_rate', 1.0)       # rad/s 云台 yaw
        self.declare_parameter('gimbal_pitch_rate', 0.6)     # rad/s 右摇杆 pitch
        self.declare_parameter('gimbal_pitch_key_rate', 0.5) # rad/s X/B 键 pitch
        self.declare_parameter('pitch_limit', 0.15)          # rad，相对接管时刻的软限位

        self.joy_topic = str(self.get_parameter('joy_topic').value)
        self.joint_topic = str(self.get_parameter('joint_topic').value)
        self.manual_cmd_topic = str(self.get_parameter('manual_cmd_topic').value)
        self.gimbal_cmd_topic = str(self.get_parameter('gimbal_cmd_topic').value)
        self.spin_request_topic = str(self.get_parameter('spin_request_topic').value)
        self.publish_rate = max(5.0, float(self.get_parameter('publish_rate').value))
        self.joy_timeout = max(0.05, float(self.get_parameter('joy_timeout').value))
        self.joint_timeout = max(0.05, float(self.get_parameter('joint_timeout').value))
        self.deadzone = min(0.5, max(0.0, float(self.get_parameter('deadzone').value)))

        self.enable_button = int(self.get_parameter('enable_button').value)
        self.turbo_button = int(self.get_parameter('turbo_button').value)
        self.btn_spin_normal = int(self.get_parameter('button_spin_normal').value)
        self.btn_spin_high = int(self.get_parameter('button_spin_high').value)
        self.btn_pitch_up = int(self.get_parameter('button_pitch_up').value)
        self.btn_pitch_down = int(self.get_parameter('button_pitch_down').value)
        self.ax_lin_x = int(self.get_parameter('axis_linear_x').value)
        self.ax_lin_y = int(self.get_parameter('axis_linear_y').value)
        self.ax_yaw = int(self.get_parameter('axis_chassis_yaw').value)
        self.ax_gim_yaw = int(self.get_parameter('axis_gimbal_yaw').value)
        self.ax_gim_pitch = int(self.get_parameter('axis_gimbal_pitch').value)

        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.linear_speed_turbo = float(self.get_parameter('linear_speed_turbo').value)
        self.yaw_rate = float(self.get_parameter('yaw_rate').value)
        self.yaw_rate_turbo = float(self.get_parameter('yaw_rate_turbo').value)
        self.gimbal_yaw_rate = float(self.get_parameter('gimbal_yaw_rate').value)
        self.gimbal_pitch_rate = float(self.get_parameter('gimbal_pitch_rate').value)
        self.gimbal_pitch_key_rate = float(self.get_parameter('gimbal_pitch_key_rate').value)
        self.pitch_limit = float(self.get_parameter('pitch_limit').value)

        self.manual_pub = self.create_publisher(Twist, self.manual_cmd_topic, 20)
        self.gimbal_pub = self.create_publisher(JointState, self.gimbal_cmd_topic, 20)
        self.spin_pub = self.create_publisher(StdUInt8, self.spin_request_topic, 10)

        self.create_subscription(Joy, self.joy_topic, self.on_joy, 20)
        self.create_subscription(JointState, self.joint_topic, self.on_joint, 50)

        self.joy = None
        self.joy_t = None
        self.fb_yaw = None
        self.fb_pitch = None
        self.fb_t = None
        self._joint_idx = None

        self.state = 'IDLE'       # IDLE / ACTIVE / FAILSAFE
        self.spin_mode = 0        # 0 / 2 / 4
        self.target_yaw = 0.0
        self.target_pitch = 0.0
        self.pitch_ref = 0.0
        self.prev_buttons = []
        self.last_tick = None
        self.last_spin_pub = None
        self.last_release_pub = None
        self.lost_joint = False
        self._warn_throttle = {}

        self.create_timer(1.0 / self.publish_rate, self.tick)
        self.get_logger().info(
            'joy_teleop ready: LB(按键%d) 接管，RB 高速，左摇杆平移，十字键左右自转，'
            '右摇杆/ X B 云台，A 小陀螺3，Y 小陀螺8（无发射）'
            % self.enable_button)

    # ------------------------------------------------------------------ inputs
    def on_joy(self, msg):
        self.joy = msg
        self.joy_t = time.monotonic()

    def on_joint(self, msg):
        idx = self._joint_idx
        if idx is None:
            try:
                idx = (msg.name.index('gimbal_yaw_joint'),
                       msg.name.index('gimbal_pitch_joint'))
            except (AttributeError, ValueError):
                return
            self._joint_idx = idx
        try:
            yaw = float(msg.position[idx[0]])
            pitch = float(msg.position[idx[1]])
        except (IndexError, TypeError, ValueError):
            self._joint_idx = None
            return
        if math.isfinite(yaw) and math.isfinite(pitch):
            self.fb_yaw = yaw
            self.fb_pitch = pitch
            self.fb_t = time.monotonic()

    def _axis(self, idx):
        if self.joy is None or idx < 0 or idx >= len(self.joy.axes):
            return 0.0
        v = float(self.joy.axes[idx])
        if not math.isfinite(v):
            return 0.0
        if abs(v) < self.deadzone:
            return 0.0
        return math.copysign((abs(v) - self.deadzone) / (1.0 - self.deadzone), v)

    def _button(self, idx):
        if self.joy is None or idx < 0 or idx >= len(self.joy.buttons):
            return False
        return bool(self.joy.buttons[idx])

    def _buttons(self):
        if self.joy is None:
            return []
        return [bool(b) for b in self.joy.buttons]

    def _rising(self, idx):
        if not self._button(idx):
            return False
        if idx >= len(self.prev_buttons):
            return True
        return not self.prev_buttons[idx]

    def _warn(self, key, text):
        now = time.monotonic()
        if now - self._warn_throttle.get(key, -1e9) > 2.0:
            self._warn_throttle[key] = now
            self.get_logger().warn(text)

    # ------------------------------------------------------------------ outputs
    def publish_manual(self, vx, vy, wz, active):
        m = Twist()
        m.linear.x = float(vx)
        m.linear.y = float(vy)
        m.linear.z = 1.0 if active else 0.0
        m.angular.z = float(wz)
        self.manual_pub.publish(m)

    def publish_gimbal(self, pitch, yaw):
        g = JointState()
        g.name = ['gimbal_pitch_joint', 'gimbal_yaw_joint']
        g.position = [float(pitch), float(yaw)]
        self.gimbal_pub.publish(g)

    def publish_spin(self, mode):
        s = StdUInt8()
        s.data = int(mode)
        self.spin_pub.publish(s)
        self.last_spin_pub = time.monotonic()

    # ------------------------------------------------------------------ state machine
    def tick(self):
        now = time.monotonic()
        dt = 0.02 if self.last_tick is None else min(max(now - self.last_tick, 0.0), 0.1)
        self.last_tick = now
        joy_fresh = self.joy is not None and self.joy_t is not None and \
            (now - self.joy_t) <= self.joy_timeout
        joint_fresh = self.fb_yaw is not None and self.fb_pitch is not None and \
            self.fb_t is not None and (now - self.fb_t) <= self.joint_timeout

        if self.state == 'IDLE':
            # 周期性发释放标志，避免上一次异常退出把手动锁存留在 mux 里
            if self.last_release_pub is None or now - self.last_release_pub > 1.0:
                self.publish_manual(0.0, 0.0, 0.0, False)
                self.last_release_pub = now
            if joy_fresh and self._button(self.enable_button):
                if not joint_fresh:
                    self._warn('nojoint', '云台关节反馈超时，暂不接受手动接管')
                    return
                self.state = 'ACTIVE'
                self.target_yaw = self.fb_yaw
                self.target_pitch = self.fb_pitch
                self.pitch_ref = self.fb_pitch
                self.spin_mode = 0
                self.lost_joint = False
                self.prev_buttons = self._buttons()
                self.last_spin_pub = None
                self.get_logger().info('手动接管开始 (LB)')
                return
            return

        if self.state == 'FAILSAFE':
            # 手柄断联：保持接管锁存并持续发零速，不自动交还导航
            self.publish_manual(0.0, 0.0, 0.0, True)
            if joy_fresh:
                if not self._button(self.enable_button):
                    self.publish_manual(0.0, 0.0, 0.0, False)
                    self.publish_spin(0)
                    self.state = 'IDLE'
                    self.spin_mode = 0
                    self.get_logger().info('手柄恢复且 LB 已松开：退出手动接管')
                elif joint_fresh:
                    self.state = 'ACTIVE'
                    self.target_yaw = self.fb_yaw
                    self.target_pitch = self.fb_pitch
                    self.pitch_ref = self.fb_pitch
                    self.spin_mode = 0
                    self.prev_buttons = self._buttons()
                    self.last_spin_pub = None
                    self.lost_joint = False
                    self.get_logger().info('手柄恢复且 LB 仍按住：恢复手动接管')
            return

        # ---------------- ACTIVE ----------------
        if not joy_fresh:
            self.state = 'FAILSAFE'
            self.publish_manual(0.0, 0.0, 0.0, True)
            self.publish_spin(0)
            self.get_logger().warn('手柄断联：保持零速锁定，等待手柄恢复')
            return

        if not self._button(self.enable_button):
            self.publish_manual(0.0, 0.0, 0.0, False)
            self.publish_spin(0)
            self.state = 'IDLE'
            self.spin_mode = 0
            self.lost_joint = False
            self.last_release_pub = now
            self.get_logger().info('松开 LB：手动接管结束')
            return

        # 小陀螺切换（A: 3 rad/s，Y: 8 rad/s）
        if self._rising(self.btn_spin_normal):
            self.spin_mode = 0 if self.spin_mode == 2 else 2
            self.get_logger().info('小陀螺 -> %d' % self.spin_mode)
        if self._rising(self.btn_spin_high):
            self.spin_mode = 0 if self.spin_mode == 4 else 4
            self.get_logger().info('小陀螺 -> %d' % self.spin_mode)

        if not joint_fresh:
            # 无 IMU 反馈时不让云台动，也不让底盘动（安全回零），保持接管锁存
            self._warn('nojoint2', '云台关节反馈丢失：底盘归零、云台停更')
            self.publish_manual(0.0, 0.0, 0.0, True)
            self.lost_joint = True
            # 小陀螺请求仍需维持，避免回落到未知模式
            if self.last_spin_pub is None or now - self.last_spin_pub > 0.1:
                self.publish_spin(self.spin_mode)
            return
        if self.lost_joint:
            self.target_yaw = self.fb_yaw
            self.target_pitch = self.fb_pitch
            self.pitch_ref = self.fb_pitch
            self.lost_joint = False

        turbo = self._button(self.turbo_button)
        vmax = self.linear_speed_turbo if turbo else self.linear_speed
        # Xbox/xpad: 左摇杆上推 = -1 -> 前进；左推 = -1 -> 左移(+y)
        vx = -self._axis(self.ax_lin_x) * vmax
        vy = -self._axis(self.ax_lin_y) * vmax
        speed = math.hypot(vx, vy)
        if speed > 1e-6 and not (math.isfinite(speed) and vmax > 0):
            vx = vy = 0.0
        elif vmax > 0 and speed > vmax:
            k = vmax / speed
            vx *= k
            vy *= k
        if not (math.isfinite(vx) and math.isfinite(vy)):
            vx = vy = 0.0

        wz = 0.0
        if self.spin_mode == 0:
            wmax = self.yaw_rate_turbo if turbo else self.yaw_rate
            # 十字键右 = +1 -> 顺时针 = 负 wz
            wz = -self._axis(self.ax_yaw) * wmax
            if not math.isfinite(wz):
                wz = 0.0

        # 云台绝对角目标：与 main 固件的 USB 云台语义一致
        yaw_rate_cmd = -self._axis(self.ax_gim_yaw) * self.gimbal_yaw_rate
        pitch_rate_cmd = -self._axis(self.ax_gim_pitch) * self.gimbal_pitch_rate
        if self._button(self.btn_pitch_up):
            pitch_rate_cmd += self.gimbal_pitch_key_rate
        if self._button(self.btn_pitch_down):
            pitch_rate_cmd -= self.gimbal_pitch_key_rate
        if not math.isfinite(yaw_rate_cmd):
            yaw_rate_cmd = 0.0
        if not math.isfinite(pitch_rate_cmd):
            pitch_rate_cmd = 0.0
        self.target_yaw = wrap(self.target_yaw + yaw_rate_cmd * dt)
        self.target_pitch = self.target_pitch + pitch_rate_cmd * dt
        lo = self.pitch_ref - abs(self.pitch_limit)
        hi = self.pitch_ref + abs(self.pitch_limit)
        self.target_pitch = max(lo, min(hi, self.target_pitch))

        self.publish_manual(vx, vy, wz, True)
        self.publish_gimbal(self.target_pitch, self.target_yaw)
        if self.last_spin_pub is None or now - self.last_spin_pub > 0.1:
            self.publish_spin(self.spin_mode)

        self.prev_buttons = self._buttons()


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publish_manual(0.0, 0.0, 0.0, False)
            node.publish_spin(0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
