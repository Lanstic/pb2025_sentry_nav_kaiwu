#!/usr/bin/env python3
"""闭环到点验收：以 /odometry 距离 + 静止确认判定，替代"看导航状态"。

为什么要另做一套判定
--------------------
1. nav 的 `status_list[-1]` 会读到上一条 goal 的残留状态，容易误判"已到点"；
2. 实测 nav 会在距目标约 0.8 m 时返回 SUCCEEDED，若直接采信就会漏掉最后一段；
3. 结束/取消绝不能发布空 `PoseStamped`（那会变成目标 (0,0)，实测把车开走 2 m），
   必须用 `goal_handle.cancel_goal_async()`。

判据
----
    到点 = |odom − goal| ≤ 0.15 m  且  连续 1 s |v_fb| < 0.02 m/s

用法
----
    python3 accept_test.py <距离m> [观察秒数]

输出
----
    到点用时、导航自称状态、odom 实际误差、观察期漂移、指令/轮速序列。
"""

import sys
import time
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

QOS_BE = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
TOL = 0.15
SETTLE_SPEED = 0.02
SETTLE_TIME = 1.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def main():
    dist = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
    post = float(sys.argv[2]) if len(sys.argv) > 2 else 12.0

    rclpy.init()
    node = Node("accept_test")
    state = {}
    node.create_subscription(Odometry, "/odometry", lambda m: state.__setitem__("odom", m), QOS_BE)
    node.create_subscription(Twist, "/cmd_vel", lambda m: state.__setitem__("cmd", m), QOS_BE)
    node.create_subscription(Twist, "/serial/robot_motion",
                             lambda m: state.__setitem__("fb", m), QOS_BE)
    node.create_subscription(JointState, "/serial/gimbal_joint_state",
                             lambda m: state.__setitem__("js", dict(zip(m.name, m.position))), 50)

    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    while not client.wait_for_server(timeout_sec=5.0):
        print("  等待 navigate_to_pose ...")
    time.sleep(1.0)
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.05)

    if "odom" not in state:
        print("  没有 /odometry")
        return 2

    def odom():
        m = state.get("odom")
        if m is None:
            return None
        p = m.pose.pose.position
        return (p.x, p.y, yaw_of(m.pose.pose.orientation))

    o0 = odom()
    gx, gy = o0[0], o0[1] + dist
    print(f"  起点 odom({o0[0]:+.2f},{o0[1]:+.2f})  目标({gx:+.2f},{gy:+.2f})  +Y {dist:.2f} m")

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = gx
    goal.pose.pose.position.y = gy
    goal.pose.pose.orientation.w = 1.0

    send_fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_fut, timeout_sec=10)
    handle = send_fut.result()
    if handle is None or not handle.accepted:
        print("  目标被拒绝")
        return 2
    result_fut = handle.get_result_async()
    print("  目标已接受")

    t0 = time.time()
    reached_at = None
    settle_since = None
    action_status = None
    rows = []
    while time.time() - t0 < 40:
        rclpy.spin_once(node, timeout_sec=0.05)
        o = odom()
        fb = state.get("fb")
        if o is not None:
            d = math.hypot(gx - o[0], gy - o[1])
            v = math.hypot(fb.linear.x, fb.linear.y) if fb else 99.0
            rows.append({"t": time.time() - t0, "d": d, "v": v, "o": o})
            if d <= TOL and v < SETTLE_SPEED:
                if settle_since is None:
                    settle_since = time.time()
                elif time.time() - settle_since >= SETTLE_TIME and reached_at is None:
                    reached_at = time.time() - t0
                    break
            else:
                settle_since = None
        if result_fut.done():
            action_status = result_fut.result().status
            if reached_at is None:
                # 导航先结束了：记下当时的真实误差
                print(f"  action 结束 status={action_status}，此时 odom 误差 "
                      f"{math.hypot(gx-o[0], gy-o[1])*1000:.0f} mm（继续等真正到点）")
        time.sleep(0.02)

    print(f"  到点判定: {'✓ ' + format(reached_at, '.1f') + ' s' if reached_at else '✗ 超时'}"
          f"   导航自称 status={action_status}")

    # 观察期
    base = odom()
    print(f"  观察 {post:.0f} s:")
    print(f"    {'t':>5}{'dist_mm':>9}{'|v|cmd':>8}{'wz_cmd':>8}{'|v|fb':>8}{'wz_fb':>8}{'odom漂移mm':>11}")
    t_w = time.time()
    last = -99.0
    while time.time() - t_w < post:
        rclpy.spin_once(node, timeout_sec=0.02)
        t = time.time() - t_w
        if t - last < 2.0:
            time.sleep(0.03)
            continue
        last = t
        o = odom()
        cmd = state.get("cmd")
        fb = state.get("fb")
        d = math.hypot(gx - o[0], gy - o[1]) * 1000
        dr = math.hypot(o[0] - base[0], o[1] - base[1]) * 1000
        print(f"    {t:5.1f}{d:>9.0f}"
              f"{math.hypot(cmd.linear.x, cmd.linear.y) if cmd else -1:>8.3f}"
              f"{cmd.angular.z if cmd else -1:>8.3f}"
              f"{math.hypot(fb.linear.x, fb.linear.y) if fb else -1:>8.3f}"
              f"{fb.angular.z if fb else -1:>8.3f}{dr:>11.1f}")
        time.sleep(0.03)

    o_e = odom()
    print(f"  最终: 距目标 {math.hypot(gx-o_e[0], gy-o_e[1])*1000:.0f} mm, "
          f"观察期位移 {math.hypot(o_e[0]-base[0], o_e[1]-base[1])*1000:.1f} mm")

    handle.cancel_goal_async()   # 只走 action，不发裸 goal
    node.destroy_node()
    rclpy.shutdown()
    return 0 if reached_at else 1


if __name__ == "__main__":
    sys.exit(main())
