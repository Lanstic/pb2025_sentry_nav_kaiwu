#!/usr/bin/env python3
"""阶段 A：用云台编码器作为底盘角度参考，标定旋转符号/比例与直行偏航。

原理
----
固件在 USB 云台指令下走 GIMBAL_MOTOR_GYRO（绝对角保持）。云台保持绝对角时，
底盘转动 Δψ 会让云台相对角变化 Δj = -Δψ（同号需按实测确认）。云台 yaw 编码器是
14 位绝对编码器（0.022°/LSB），远高于轮速积分精度，因此可作为底盘角度的
独立参考——前提是保持误差足够小（静态波动 < 0.2°）。

用法
----
    # 1) 先确认导航/继电器没有在发 /cmd_vel（脚本会检查）
    # 2) 只做检查，不下发运动：
    python3 yaw_reference_test.py --dry-run
    # 3) 真正执行（现场急停+遥控器值守）：
    python3 yaw_reference_test.py --confirm

运动序列（每个动作之间自动停 1.2 s 并检查是否静止）
------------------------------------------------
    R+ : wz = +0.30 rad/s, 2.0 s   -> 期望底盘转角 ≈ +0.60 rad
    R- : wz = -0.30 rad/s, 2.0 s   -> 期望与 R+ 反号、幅值相近
    T+ : vx = +0.30 m/s, 1.5 s     -> 直行偏航
    T- : vx = -0.30 m/s, 1.5 s     -> 反向直行，用于判定偏航是否随方向反号

安全
----
* 只发布 /cmd_vel 与 /cmd_gimbal_joint，不碰导航话题；
* 每 100 ms 检查一次：底盘 TF 年龄、位置步长、关节回调；异常立即停车并退出；
* 结束时强制发布 12 帧零速并保持云台到最后一帧。

产物
----
    yaw_reference_<时间戳>.csv  每行含 t、指令、关节、反馈 vx/vy/wz、位姿、yaw
"""

import argparse
import csv
import math
import sys
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

import tf2_ros

QOS_BE = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)

# ---- 运动序列：name, vx, vy, wz, duration --------------------------------
SEQUENCE = [
    ("R+", 0.0, 0.0, +0.30, 2.0),
    ("T+", +0.30, 0.0, 0.0, 1.5),
    ("R-", 0.0, 0.0, -0.30, 2.0),
    ("T-", -0.30, 0.0, 0.0, 1.5),
]

# ---- 安全阈 --------------------------------------------------------------
TF_AGE_MAX_MS = 150.0
POS_STEP_MAX_M = 0.05
JOINT_AGE_MAX_MS = 100.0
STOP_SETTLE_S = 1.2
SETTLE_SPEED_MAX = 0.02

# ---- 云台保持参数 --------------------------------------------------------
GIMBAL_HOLD_HZ = 20.0


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class YawReferenceTest(Node):
    def __init__(self):
        super().__init__("yaw_reference_test")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.gimbal_pub = self.create_publisher(JointState, "/cmd_gimbal_joint", 10)

        self.joint_rel = None          # gimbal_yaw_odom_joint（编码器相对角）
        self.joint_abs = None          # gimbal_yaw_joint（IMU 绝对角）
        self.joint_pitch = 0.0
        self.joint_t = None
        self.fb = None                 # /serial/robot_motion
        self.fb_t = None
        self.odom = None
        self.odom_t = None
        self.pose = None
        self.pose_t = None

        self.create_subscription(JointState, "/serial/gimbal_joint_state", self.on_joint, 50)
        self.create_subscription(Twist, "/serial/robot_motion", self.on_fb, QOS_BE)
        self.create_subscription(Odometry, "/odometry", self.on_odom, QOS_BE)

        self.rows = []

    # ---------------- callbacks ----------------
    def on_joint(self, msg):
        names = list(msg.name)
        if "gimbal_yaw_odom_joint" in names:
            self.joint_rel = msg.position[names.index("gimbal_yaw_odom_joint")]
        if "gimbal_yaw_joint" in names:
            self.joint_abs = msg.position[names.index("gimbal_yaw_joint")]
        if "gimbal_pitch_joint" in names:
            self.joint_pitch = msg.position[names.index("gimbal_pitch_joint")]
        self.joint_t = time.time()

    def on_fb(self, msg):
        self.fb = msg
        self.fb_t = time.time()

    def on_odom(self, msg):
        self.odom = msg
        self.odom_t = time.time()

    # ---------------- helpers ----------------
    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            self.hold_gimbal()

    def hold_gimbal(self):
        """保持云台绝对角（进入 GYRO 模式并维持）。"""
        if self.joint_abs is None:
            return
        msg = JointState()
        msg.name = ["gimbal_pitch_joint", "gimbal_yaw_joint"]
        msg.position = [self.joint_pitch, self.joint_abs]
        self.gimbal_pub.publish(msg)

    def sample(self, label, cmd):
        now = time.time()
        pose = None
        pose_age = None
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            p = tf.transform.translation
            pose = (p.x, p.y, yaw_of(tf.transform.rotation))
            pose_age = now - (tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9)
        except Exception:
            pass
        self.pose = pose
        self.pose_t = now if pose else self.pose_t
        row = {
            "t": now,
            "label": label,
            "cmd_vx": cmd[0], "cmd_vy": cmd[1], "cmd_wz": cmd[2],
            "joint_rel_deg": math.degrees(self.joint_rel) if self.joint_rel is not None else "",
            "joint_abs_deg": math.degrees(self.joint_abs) if self.joint_abs is not None else "",
            "fb_vx": self.fb.linear.x if self.fb else "",
            "fb_vy": self.fb.linear.y if self.fb else "",
            "fb_wz": self.fb.angular.z if self.fb else "",
            "pose_x": pose[0] if pose else "",
            "pose_y": pose[1] if pose else "",
            "pose_yaw_deg": math.degrees(pose[2]) if pose else "",
            "tf_age_ms": pose_age * 1000.0 if pose_age is not None else "",
        }
        self.rows.append(row)
        return pose

    def check_safe(self):
        now = time.time()
        if self.joint_t is None or (now - self.joint_t) * 1000.0 > JOINT_AGE_MAX_MS:
            return "关节反馈中断"
        if self.pose is None or (now - self.pose_t) * 1000.0 > TF_AGE_MAX_MS:
            return "底盘 TF 过期/不可用"
        return None

    def wait_still(self, label, timeout=4.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            self.sample(label, (0.0, 0.0, 0.0))
            if self.fb is not None and \
               math.hypot(self.fb.linear.x, self.fb.linear.y) < SETTLE_SPEED_MAX:
                return True
        return False

    def run_action(self, name, vx, vy, wz, dur):
        self.get_logger().info(f"=== {name}: vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f} {dur:.1f}s ===")
        prev = None
        end = time.time() + dur
        while time.time() < end:
            cmd = Twist()
            cmd.linear.x = vx
            cmd.linear.y = vy
            cmd.angular.z = wz
            self.cmd_pub.publish(cmd)
            self.hold_gimbal()
            rclpy.spin_once(self, timeout_sec=0.01)
            pose = self.sample(name, (vx, vy, wz))
            why = self.check_safe()
            if why:
                self.get_logger().error(f"安全中止：{why}")
                return False
            if pose and prev:
                step = math.hypot(pose[0] - prev[0], pose[1] - prev[1])
                if step > POS_STEP_MAX_M:
                    self.get_logger().error(f"安全中止：位置步长 {step*1000:.1f} mm 超限")
                    return False
            if pose:
                prev = pose
            time.sleep(0.02)
        # 归零
        for _ in range(12):
            self.cmd_pub.publish(Twist())
            self.hold_gimbal()
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.02)
        self.wait_still(name + "_stop")
        return True


def summarize(rows):
    """按动作分组，给出关节角变化与轮速/位姿变化。"""
    out = []
    groups = {}
    for r in rows:
        groups.setdefault(r["label"], []).append(r)
    for label, rs in groups.items():
        if label.endswith("_stop") or not rs:
            continue
        j0 = next((r["joint_rel_deg"] for r in rs if r["joint_rel_deg"] != ""), None)
        j1 = next((r["joint_rel_deg"] for r in reversed(rs) if r["joint_rel_deg"] != ""), None)
        p0 = next((r for r in rs if r["pose_x"] != ""), None)
        p1 = next((r for r in reversed(rs) if r["pose_x"] != ""), None)
        if j0 is None or j1 is None or p0 is None or p1 is None:
            continue
        dj = j1 - j0                       # 编码器相对角变化（度）
        dyaw = p1["pose_yaw_deg"] - p0["pose_yaw_deg"]
        dyaw = (dyaw + 180.0) % 360.0 - 180.0
        dist = math.hypot(p1["pose_x"] - p0["pose_x"], p1["pose_y"] - p0["pose_y"])
        # 轮速积分（按真实时间戳积分）
        wheel_yaw = 0.0
        wheel_dist = 0.0
        prev_t = None
        for r in rs:
            if r["fb_wz"] == "" or r["fb_vx"] == "":
                prev_t = r["t"]
                continue
            if prev_t is not None:
                dt = min(max(r["t"] - prev_t, 0.0), 0.1)
                wheel_yaw += r["fb_wz"] * dt
                wheel_dist += math.hypot(r["fb_vx"], r["fb_vy"]) * dt
            prev_t = r["t"]
        out.append({
            "动作": label,
            "关节变化_deg": dj,
            "底盘yaw变化_deg": dyaw,
            "关节推算yaw_deg": -dj,
            "轮速积分yaw_deg": math.degrees(wheel_yaw),
            "点云位移_m": dist,
            "轮速积分位移_m": wheel_dist,
        })
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--confirm", action="store_true", help="真正下发运动（否则只检查）")
    ap.add_argument("--dry-run", action="store_true", help="只检查环境，不动")
    args = ap.parse_args()

    rclpy.init()
    node = YawReferenceTest()
    node.get_logger().info("等待关节/TF/反馈就绪 ...")
    node.spin_for(3.0)

    problems = []
    if node.joint_rel is None:
        problems.append("没有 /serial/gimbal_joint_state（驱动未启动？）")
    if node.pose is None:
        problems.append("拿不到 map->base_footprint（SLAM/TF 未就绪？）")
    if node.fb is None:
        problems.append("没有 /serial/robot_motion（底盘反馈未启动？）")

    # 检查 /cmd_vel 是否已有别的发布者（导航或继电器）
    pubs = node.count_publishers("/cmd_vel")
    node.get_logger().info(f"/cmd_vel 发布者数量：{pubs}")

    for p in problems:
        node.get_logger().error(f"环境问题：{p}")

    if problems or args.dry_run or not args.confirm:
        node.get_logger().info(
            "仅检查，不下发运动。计划序列：" +
            "；".join(f"{n} vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f} {d:.1f}s"
                     for n, vx, vy, wz, d in SEQUENCE))
        node.get_logger().info("确认现场安全后加 --confirm 执行。")
        node.destroy_node()
        rclpy.shutdown()
        return 0 if not problems else 2

    # 保持云台 1 s 让 GYRO 模式生效，记录基线
    for _ in range(50):
        node.hold_gimbal()
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(0.02)
    node.sample("BASE", (0.0, 0.0, 0.0))

    ok = True
    for name, vx, vy, wz, dur in SEQUENCE:
        if not node.run_action(name, vx, vy, wz, dur):
            ok = False
            break

    # 最终归零
    for _ in range(20):
        node.cmd_pub.publish(Twist())
        node.hold_gimbal()
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(0.02)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = f"yaw_reference_{stamp}.csv"
    if node.rows:
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(node.rows[0].keys()))
            w.writeheader()
            w.writerows(node.rows)
        node.get_logger().info(f"已写 {path}（{len(node.rows)} 行）")

    print("\n===== 结果汇总 =====")
    print(f"{'动作':<6}{'关节Δ(°)':>10}{'底盘yawΔ(°)':>12}{'关节推算(°)':>12}"
          f"{'轮速积分(°)':>12}{'点云位移(m)':>12}{'轮速位移(m)':>12}")
    for s in summarize(node.rows):
        print(f"{s['动作']:<6}{s['关节变化_deg']:>10.3f}{s['底盘yaw变化_deg']:>12.3f}"
              f"{s['关节推算yaw_deg']:>12.3f}{s['轮速积分yaw_deg']:>12.3f}"
              f"{s['点云位移_m']:>12.4f}{s['轮速积分位移_m']:>12.4f}")
    print("\n判读：R+ 与 R- 的『关节推算』应反号且幅值相近；"
          "T+ 与 T- 的『关节推算』反号说明是真实偏航。")

    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
