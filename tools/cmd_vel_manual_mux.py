#!/usr/bin/env python3
"""导航速度与手柄手动速度的优先级 mux（放在继电器 chassis_drive 之前）。

输入：
  /cmd_vel_raw     导航链路（fake_vel_transform 输出）
  /cmd_vel_manual  joy_teleop 输出；linear.z > 0.5 表示手动接管，<= 0.5 表示释放
输出：
  /cmd_vel_relay_input（继电器 input_cmd_topic；输入/输出都在云台坐标系）

规则：
  * 手动接管期间只转发 /cmd_vel_manual；导航速度被屏蔽。
  * 手动速度超过 manual_timeout 未刷新 -> 持续输出零速（fail-safe，不回落导航）。
  * 收到释放标志（linear.z <= 0.5）-> 立即输出一帧零速并恢复转发导航速度。
  * 没有接管时，导航 Twist 到达即原样转发（保持原有频率与延迟）。
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist


class CmdVelManualMux(Node):
    def __init__(self):
        super().__init__('cmd_vel_manual_mux')
        self.declare_parameter('nav_topic', '/cmd_vel_raw')
        self.declare_parameter('manual_topic', '/cmd_vel_manual')
        self.declare_parameter('output_topic', '/cmd_vel_relay_input')
        self.declare_parameter('manual_timeout', 0.25)
        self.declare_parameter('publish_rate', 50.0)

        self.nav_topic = str(self.get_parameter('nav_topic').value)
        self.manual_topic = str(self.get_parameter('manual_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.manual_timeout = max(0.05, float(self.get_parameter('manual_timeout').value))
        rate = max(5.0, float(self.get_parameter('publish_rate').value))

        self.pub = self.create_publisher(Twist, self.output_topic, 20)
        self.create_subscription(Twist, self.nav_topic, self.on_nav, 20)
        self.create_subscription(Twist, self.manual_topic, self.on_manual, 20)

        self.manual_active = False
        self.manual_cmd = None
        self.manual_t = None
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            'cmd_vel_manual_mux: nav=%s manual=%s -> %s'
            % (self.nav_topic, self.manual_topic, self.output_topic))

    def on_nav(self, msg):
        if not self.manual_active:
            self.pub.publish(msg)

    def on_manual(self, msg):
        active = math.isfinite(msg.linear.z) and msg.linear.z > 0.5
        if active:
            if not self.manual_active:
                self.get_logger().info('手动接管 ON：屏蔽导航速度')
            self.manual_active = True
            self.manual_cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.manual_t = time.monotonic()
        else:
            if self.manual_active:
                self.manual_active = False
                self.manual_cmd = None
                self.manual_t = None
                self.get_logger().info('手动接管 OFF：立即归零并恢复导航转发')
                self.pub.publish(Twist())

    def tick(self):
        if not self.manual_active:
            return
        out = Twist()
        fresh = (self.manual_t is not None
                 and time.monotonic() - self.manual_t <= self.manual_timeout)
        if fresh and self.manual_cmd is not None:
            vx, vy, wz = self.manual_cmd
            if math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz):
                out.linear.x = vx
                out.linear.y = vy
                out.angular.z = wz
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelManualMux()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
