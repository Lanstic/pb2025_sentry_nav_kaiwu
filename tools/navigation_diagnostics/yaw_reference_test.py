#!/usr/bin/env python3
"""阶段 A（修正版）：用底盘 INS 作为角度真值，标定旋转符号/比例与直行偏航。

关键结构（2026-12-13 实车确认）
--------------------------------
* `gimbal_yaw_joint`（关节消息第 3 项）**不是云台角，而是底盘 INS 角**。
  主板 BMI088 装在底盘上；云台 yaw 电机只有编码器。
* 雷达（Livox MID-360）自带 IMU，装在云台上；point_lio 的位姿与 `base_footprint`
  跟的是**雷达/云台**，所以云台一动 TF 就动，与底盘无关。
* 因此：**底盘角度真值 = `gimbal_yaw_joint`**，50 Hz、无 TF 延迟、无需锁云台。

本脚本因此**不发布任何云台指令**，只发 `/cmd_vel`。

用法
----
    python3 yaw_reference_test.py --dry-run     # 只检查环境
    python3 yaw_reference_test.py --confirm     # 执行（现场急停+遥控器值守）

运动序列（每段之间停 1.2 s 并确认静止）
------------------------------------
    R+ : wz=+0.30 2.0 s     T+ : vx=+0.30 1.5 s
    R- : wz=-0.30 2.0 s     T- : vx=-0.30 1.5 s

安全中止
--------
* 底盘 IMU 反馈中断 > 100 ms
* 轮速反馈出现未指令的 runaway：|fb| > 0.6 m/s 或 |fb_wz| > 0.6 rad/s 且指令为零
* IMU 角单帧跳变 > 15°
"""

import argparse
import csv
import math
import sys
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

QOS_BE = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)

SEQUENCE = [
    ("R+", 0.0, 0.0, +0.30, 2.0),
    ("T+", +0.30, 0.0, 0.0, 1.5),
    ("R-", 0.0, 0.0, -0.30, 2.0),
    ("T-", -0.30, 0.0, 0.0, 1.5),
]

JOINT_AGE_MAX_MS = 100.0
IMU_JUMP_MAX_DEG = 15.0
RUNAWAY_SPEED = 0.60
RUNAWAY_WZ = 0.60
STOP_SETTLE_S = 1.2
SETTLE_SPEED_MAX = 0.03


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class YawRefTest(Node):
    def __init__(self):
        super().__init__("yaw_reference_test")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.ins_yaw = None        # gimbal_yaw_joint == 底盘 INS 角
        self.joint_rel = None      # gimbal_yaw_odom_joint == 云台相对角（参考用）
        self.joint_t = None
        self.fb = None
        self.fb_t = None
        self.rows = []

        self.create_subscription(JointState, "/serial/gimbal_joint_state", self.on_joint, 50)
        self.create_subscription(Twist, "/serial/robot_motion", self.on_fb, QOS_BE)

    def on_joint(self, msg):
        names = list(msg.name)
        if "gimbal_yaw_joint" in names:
            self.ins_yaw = msg.position[names.index("gimbal_yaw_joint")]
        if "gimbal_yaw_odom_joint" in names:
            self.joint_rel = msg.position[names.index("gimbal_yaw_odom_joint")]
        self.joint_t = time.time()

    def on_fb(self, msg):
        self.fb = msg
        self.fb_t = time.time()

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            self.sample("INIT", (0.0, 0.0, 0.0))

    def sample(self, label, cmd):
        now = time.time()
        row = {
            "t": now, "label": label,
            "cmd_vx": cmd[0], "cmd_vy": cmd[1], "cmd_wz": cmd[2],
            "gimbal_rel_deg": math.degrees(self.joint_rel) if self.joint_rel is not None else "",
            "ins_yaw_deg": math.degrees(self.ins_yaw) if self.ins_yaw is not None else "",
            "joint_rel_deg": math.degrees(self.joint_rel) if self.joint_rel is not None else "",
            "fb_vx": self.fb.linear.x if self.fb else "",
            "fb_vy": self.fb.linear.y if self.fb else "",
            "fb_wz": self.fb.angular.z if self.fb else "",
        }
        self.rows.append(row)
        return row

    def wait_still(self, label, timeout=4.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            self.sample(label, (0.0, 0.0, 0.0))
            if self.fb is not None and \
               math.hypot(self.fb.linear.x, self.fb.linear.y) < SETTLE_SPEED_MAX and \
               abs(self.fb.angular.z) < 0.05:
                return True
        return False

    def run_action(self, name, vx, vy, wz, dur):
        self.get_logger().info(f"=== {name}: vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f} {dur:.1f}s ===")
        prev_ins = self.ins_yaw
        end = time.time() + dur
        while time.time() < end:
            # 固件把 USB (vx,vy) 当作云台系速度，再用云台相对角转到车体系：
            #   vx_ch =  cos(rel)*vx_g + sin(rel)*vy_g
            #   vy_ch = -sin(rel)*vx_g + cos(rel)*vy_g
            # 我们想要车体系方向 (vx,vy)，故先做逆变换：
            rel = self.joint_rel if self.joint_rel is not None else 0.0
            c, s = math.cos(rel), math.sin(rel)
            vx_g = c * vx - s * vy
            vy_g = s * vx + c * vy
            cmd = Twist()
            cmd.linear.x = vx_g
            cmd.linear.y = vy_g
            cmd.angular.z = wz
            self.cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.01)
            self.sample(name, (vx, vy, wz))
            now = time.time()
            if self.joint_t is None or (now - self.joint_t) * 1000 > JOINT_AGE_MAX_MS:
                self.get_logger().error("安全中止：底盘 IMU 反馈中断")
                return False
            if self.ins_yaw is not None and prev_ins is not None:
                if abs(math.degrees(wrap(self.ins_yaw - prev_ins))) > IMU_JUMP_MAX_DEG:
                    self.get_logger().error("安全中止：IMU 角单帧跳变超限")
                    return False
                prev_ins = self.ins_yaw
            if self.fb is not None:
                speed = math.hypot(self.fb.linear.x, self.fb.linear.y)
                if (abs(wz) < 1e-3 and abs(vx) < 1e-3 and abs(vy) < 1e-3
                        and (speed > RUNAWAY_SPEED or abs(self.fb.angular.z) > RUNAWAY_WZ)):
                    self.get_logger().error("安全中止：未指令的 runaway")
                    return False
                if speed > max(0.6, 2.0 * max(abs(vx), abs(vy))) + 0.3:
                    self.get_logger().error(f"安全中止：速度反馈 {speed:.2f} 超过指令")
                    return False
            time.sleep(0.02)
        for _ in range(15):
            self.cmd_pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.02)
        self.wait_still(name + "_stop")
        return True


def summarize(rows):
    groups = {}
    for r in rows:
        groups.setdefault(r["label"], []).append(r)
    out = []
    for label, rs in groups.items():
        if label.endswith("_stop") or label in ("INIT", "BASE"):
            continue
        valid = [r for r in rs if r["ins_yaw_deg"] != "" and r["fb_wz"] != ""]
        if len(valid) < 5:
            continue
        # 底盘 IMU 角变化（去卷绕）
        a0, a1 = valid[0]["ins_yaw_deg"], valid[-1]["ins_yaw_deg"]
        d_ins = (a1 - a0 + 180.0) % 360.0 - 180.0
        # 轮速积分（真实 dt）
        wyaw = 0.0
        wdist = 0.0
        prev_t = None
        for r in valid:
            if prev_t is not None:
                dt = min(max(r["t"] - prev_t, 0.0), 0.1)
                wyaw += float(r["fb_wz"]) * dt
                wdist += math.hypot(float(r["fb_vx"]), float(r["fb_vy"])) * dt
            prev_t = r["t"]
        out.append({
            "动作": label,
            "IMU底盘yawΔ_deg": d_ins,
            "轮速积分yaw_deg": math.degrees(wyaw),
            "轮速积分位移_m": wdist,
            "yaw比(轮/IMU)": (math.degrees(wyaw) / d_ins) if abs(d_ins) > 0.05 else float("nan"),
        })
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--confirm", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    rclpy.init()
    node = YawRefTest()
    node.get_logger().info("等待底盘 IMU / 速度反馈就绪 ...")
    node.spin_for(3.0)

    problems = []
    if node.ins_yaw is None:
        problems.append("没有 gimbal_yaw_joint（底盘 INS）")
    if node.fb is None:
        problems.append("没有 /serial/robot_motion")
    for p in problems:
        node.get_logger().error(f"环境问题：{p}")
    node.get_logger().info(f"/cmd_vel 发布者数量：{node.count_publishers('/cmd_vel')}")

    if problems or args.dry_run or not args.confirm:
        node.get_logger().info("仅检查。计划：" + "；".join(
            f"{n} vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f} {d:.1f}s" for n, vx, vy, wz, d in SEQUENCE))
        node.get_logger().info("确认现场安全后加 --confirm 执行。")
        node.destroy_node()
        rclpy.shutdown()
        return 0 if not problems else 2

    node.sample("BASE", (0.0, 0.0, 0.0))
    ok = True
    for name, vx, vy, wz, dur in SEQUENCE:
        if not node.run_action(name, vx, vy, wz, dur):
            ok = False
            break
    for _ in range(20):
        node.cmd_pub.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(0.02)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = f"yaw_reference_{stamp}.csv"
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(node.rows[0].keys()))
        w.writeheader()
        w.writerows(node.rows)
    node.get_logger().info(f"已写 {path}（{len(node.rows)} 行）")

    print("\n===== 结果汇总 =====")
    print(f"{'动作':<6}{'IMU底盘yawΔ(°)':>16}{'轮速积分yaw(°)':>16}"
          f"{'轮速位移(m)':>13}{'比值(轮/IMU)':>14}")
    for s in summarize(node.rows):
        print(f"{s['动作']:<6}{s['IMU底盘yawΔ_deg']:>16.3f}{s['轮速积分yaw_deg']:>16.3f}"
              f"{s['轮速积分位移_m']:>13.4f}{s['yaw比(轮/IMU)']:>14.3f}")
    print("\n判读：")
    print("  R+ 与 R- 的 IMU 变化应反号且幅值相近（≈±0.60 rad = ±34.4°）")
    print("  T+ 与 T- 的 IMU 变化若反号 → 直行偏航真实；若同号 → 系统性偏置/安装倾斜")
    print("  『比值(轮/IMU)』接近 1.00 说明轮心距 D 标定正确")

    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
