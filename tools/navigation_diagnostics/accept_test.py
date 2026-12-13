#!/usr/bin/env python3
"""按本次 action、同步位姿和持续停稳验收到点。用法为 accept_test.py 距离m [观察秒数]。"""
from collections import deque
import math
import sys
import time

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class Arrival:
    """Evaluate independent odometry stamps only while continuously stationary."""

    def __init__(self):
        self.samples = deque()
        self.last = None
        self.since = None

    def update(self, now, status, distance, speed, command, fresh, *, stamp=None):
        # Replay callers without ROS use the sample time as their unique ID.
        stamp = now if stamp is None else stamp
        if self.last is not None and not 0 <= now - self.last <= .1:
            self.samples.clear()
            self.since = None
        self.last = now
        if (not fresh or status != GoalStatus.STATUS_SUCCEEDED or
                not (0 <= distance <= .125 and 0 <= speed < .02 and 0 <= command < 1e-6)
                or (self.samples and stamp < self.samples[-1][1])):
            self.samples.clear()
            self.since = None
            return False
        if self.since is None:
            self.since = now
        if not self.samples or stamp != self.samples[-1][1]:
            self.samples.append((now, stamp, distance))
        while self.samples and now - self.samples[0][0] > 1.:
            self.samples.popleft()
        count = len(self.samples)
        if (now - self.since < 1. or count < 10 or
                self.samples[-1][0] - self.samples[0][0] < .85):
            return False
        # Conservative margin against zero-mean jitter. A single repeated pose
        # must never be counted as many independent observations.
        mean = sum(d for _, _, d in self.samples) / count
        variance = sum((d-mean)**2 for _, _, d in self.samples) / (count-1)
        return mean + 2*math.sqrt(variance/count) <= .075


class Monitor:
    def __init__(self, node):
        self.node = node
        self.state = {}
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, node)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, kind in [('odometry', Odometry), ('cmd_vel', Twist),
                            ('serial/robot_motion', Twist)]:
            node.create_subscription(kind, topic, lambda m, t=topic: self.store(t, m), qos)

    def store(self, topic, msg):
        self.state[topic] = time.monotonic(), msg

    def sample(self):
        now = time.monotonic()
        if len(self.state) != 3 or any(now-t > (.125 if k == 'odometry' else .1)
                                       for k, (t, _) in self.state.items()):
            return None
        odom = self.state['odometry'][1]
        stamp = rclpy.time.Time.from_msg(odom.header.stamp)
        self.stamp_ns = stamp.nanoseconds
        age = (self.node.get_clock().now() - stamp).nanoseconds * 1e-9
        if not 0 <= age <= .125 or not odom.header.frame_id:
            return None
        try:
            tf = self.buf.lookup_transform('map', odom.header.frame_id, stamp).transform
        except tf2_ros.TransformException:
            return None
        q, p = tf.rotation, odom.pose.pose.position
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        x = tf.translation.x + c*p.x - s*p.y
        y = tf.translation.y + s*p.x + c*p.y
        fb, cmd = (self.state[k][1] for k in ('serial/robot_motion', 'cmd_vel'))
        speeds = [math.hypot(m.linear.x, m.linear.y) for m in (fb, cmd)]
        values = (x, y, age, *speeds, abs(fb.angular.z), abs(cmd.angular.z))
        return values if all(map(math.isfinite, values)) else None


def run(node, dist, post):
    monitor = Monitor(node)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    if not client.wait_for_server(timeout_sec=5.):
        print('导航服务不可用')
        return 2
    deadline = time.monotonic()+5
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.02)
        sample = monitor.sample()
        if sample and sample[3] < .02 and sample[4] < 1e-6 and sample[5] < .02 and sample[6] < 1e-6:
            break
    else:
        print('缺少新鲜位姿、TF 或静止反馈，未发送目标')
        return 2
    gx, gy = sample[0], sample[1]+dist
    print(f'map 目标 ({gx:+.3f}, {gy:+.3f})')
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
    goal.pose.pose.orientation.w = 1.
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
    handle = future.result()
    if not handle or not handle.accepted:
        print('未收到目标受理确认')
        return 2

    result = handle.get_result_async()
    gate = Arrival()
    start = time.monotonic()
    last_log = start - 1.
    status = None
    settled = None
    try:
        while time.monotonic() - start < 40 + (post if settled else 0):
            rclpy.spin_once(node, timeout_sec=.01)
            now = time.monotonic()
            sample = monitor.sample()
            if not sample:
                print('位姿、TF 或速度过期，终止验收')
                return 1
            x, y, age, fb, cmd, wz, cmd_wz = sample
            d = math.hypot(x-gx, y-gy)
            if result.done() and status is None:
                status = result.result().status
                print(f'action status={status} error_mm={d*1000:.1f} age_ms={age*1000:.1f}')
                if status != GoalStatus.STATUS_SUCCEEDED:
                    return 1
            if now - last_log >= .5:
                print(f't={now-start:.2f} error_mm={d*1000:.1f} age_ms={age*1000:.1f} '
                      f'cmd={cmd:.3f} fb={fb:.3f} wz={wz:.3f}')
                last_log = now
            stable = gate.update(now, status, d, fb, cmd, wz < .02 and cmd_wz < 1e-6,
                                 stamp=monitor.stamp_ns)
            if settled is None and stable:
                settled = now, x, y
            if settled:
                if not stable:
                    print('观察期失去停稳条件')
                    return 1
                if now-settled[0] >= post:
                    drift = math.hypot(x-settled[1], y-settled[2])
                    print(f'停稳通过 error_mm={d*1000:.1f} drift_mm={drift*1000:.1f}')
                    return 0
        print('验收超时')
        return 1
    finally:
        if not result.done() and rclpy.ok():
            rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=2.)


def main():
    distance = float(sys.argv[1]) if len(sys.argv) > 1 else 1.
    post = float(sys.argv[2]) if len(sys.argv) > 2 else 12.
    if not (math.isfinite(distance) and math.isfinite(post) and post >= 0):
        return 2
    rclpy.init()
    node = Node('accept_test')
    try:
        return run(node, distance, post)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
