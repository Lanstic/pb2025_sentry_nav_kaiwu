#!/usr/bin/env python3
"""直行贴线测试：从代价地图挑自由目标，度量绕行比与偏离规划线。

为什么不用"当前位置 + 固定距离"当目标
--------------------------------------
围挡场地里那样算出的目标经常落在墙里（实测目标格 cost=99、5x5 邻域全 99~100），
planner 会正确地拒绝规划，然后 BT 无限跑恢复动作 —— 看起来像"绕来绕去"，
实际是测试脚本把目标设在了不可达处。

判据
----
    绕行比 = 轨迹长度 / 起终点直线距离     （理想 ≈1.0，>1.5 视为绕行）
    偏离规划线 = 每个轨迹点到规划路径的最小距离

用法
----
    python3 straight_track.py [期望距离m]
"""

import sys
import time
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path, Odometry, OccupancyGrid


QBE = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
QCM = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main():
    want = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
    rclpy.init()
    node = Node("straight_track")
    S = {}
    node.create_subscription(Path, "/plan", lambda m: S.__setitem__("plan", m), 10)
    node.create_subscription(Odometry, "/odometry", lambda m: S.__setitem__("odom", m), QBE)
    node.create_subscription(OccupancyGrid, "/global_costmap/costmap",
                             lambda m: S.__setitem__("cm", m), QCM)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    while not client.wait_for_server(timeout_sec=5.0):
        print("  等待 navigate_to_pose ...")

    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.05)
        if "odom" in S and "cm" in S:
            break
    if "cm" not in S:
        print("  收不到 /global_costmap/costmap")
        return 2

    cm = S["cm"]
    info, data = cm.info, cm.data
    ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution

    def cost(x, y):
        ci, cj = int((x - ox) / res), int((y - oy) / res)
        if not (0 <= ci < info.width and 0 <= cj < info.height):
            return None
        return data[cj * info.width + ci]

    p = S["odom"].pose.pose.position
    x0, y0 = float(p.x), float(p.y)

    # 选一条整段都自由的射线（先长后短，8 个方向）
    best = None
    for d in (want, want * 0.8, want * 0.6, want * 0.4):
        for k in range(8):
            ang = k * math.pi / 4.0
            gx, gy = x0 + d * math.cos(ang), y0 + d * math.sin(ang)
            ok = True
            for i in range(1, 9):
                t = i / 8.0
                v = cost(x0 + (gx - x0) * t, y0 + (gy - y0) * t)
                if v is None or v >= 50:
                    ok = False
                    break
            if ok:
                best = (gx, gy, d, ang)
                break
        if best:
            break
    if not best:
        print("  周围没有自由方向（场地太窄）")
        return 2

    gx, gy, d, ang = best
    print(f"  起点 odom({x0:+.2f},{y0:+.2f})  目标({gx:+.2f},{gy:+.2f})  "
          f"距离 {d:.2f} m  方向 {math.degrees(ang):+.0f}°")
    print(f"  起点 cost={cost(x0, y0)}  目标 cost={cost(gx, gy)}")

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = gx
    goal.pose.pose.position.y = gy
    goal.pose.pose.orientation.w = 1.0

    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    handle = fut.result()
    if handle is None or not handle.accepted:
        print("  目标被拒绝")
        return 2
    result_fut = handle.get_result_async()

    traj, plans = [], []
    t0 = time.time()
    status = None
    while time.time() - t0 < 35:
        rclpy.spin_once(node, timeout_sec=0.02)
        time.sleep(0.02)
        m = S.get("odom")
        if m is not None:
            q = m.pose.pose.position
            traj.append((float(q.x), float(q.y)))
        pl = S.get("plan")
        if pl is not None:
            plans.append([(w.pose.position.x, w.pose.position.y) for w in pl.poses])
        if result_fut.done():
            status = result_fut.result().status
            break
    elapsed = time.time() - t0

    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.02)
    m = S["odom"]
    xe, ye = float(m.pose.pose.position.x), float(m.pose.pose.position.y)

    length = sum(math.hypot(traj[i][0] - traj[i - 1][0], traj[i][1] - traj[i - 1][1])
                 for i in range(1, len(traj)))
    straight = math.hypot(xe - x0, ye - y0)
    print(f"  结束 status={status} {elapsed:.1f}s  终点误差 {math.hypot(gx-xe, gy-ye)*1000:.0f} mm")
    print(f"  轨迹 {length:.2f} m / 直线 {straight:.2f} m  绕行比 {length/max(straight,1e-6):.2f}")
    if plans:
        pl = plans[-1]
        devs = sorted(min(math.hypot(x - px, y - py) for (px, py) in pl) for (x, y) in traj[::2])
        print(f"  规划 {len(pl)} 点  偏离规划线 中位 {devs[len(devs)//2]*1000:.0f} mm  "
              f"最大 {devs[-1]*1000:.0f} mm")
    else:
        print("  无 /plan")

    handle.cancel_goal_async()
    node.destroy_node()
    rclpy.shutdown()
    return 0 if status == 4 else 1


if __name__ == "__main__":
    sys.exit(main())
