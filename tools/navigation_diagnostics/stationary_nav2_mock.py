#!/usr/bin/env python3
"""Stationary NavigateToPose action server for in-place decision tests.

Accepts navigation goals and holds them as active without publishing any
/cmd_vel or moving the robot.  Goals remain active until cancelled (e.g. by
EngageTarget preemption) or server shutdown.  Publishes an identity
map->base_footprint TF so the decision node can report a region.
"""

import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from tf2_ros import TransformBroadcaster


class StationaryNavMock(Node):
    def __init__(self):
        super().__init__('stationary_nav2_mock')
        self._stop = threading.Event()
        self._group = ReentrantCallbackGroup()
        self._tf = TransformBroadcaster(self)
        self._server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self._group,
        )
        self.create_timer(0.05, self.publish_tf)
        self.get_logger().info('stationary NavigateToPose mock ready (no /cmd_vel output)')

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_footprint'
        t.transform.rotation.w = 1.0
        self._tf.sendTransform(t)

    def goal_callback(self, goal_request):
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        p = goal_handle.request.pose.pose.position
        self.get_logger().info(
            f'goal accepted ({p.x:.2f}, {p.y:.2f}); holding without motion')
        while rclpy.ok() and not self._stop.is_set():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('goal canceled')
                return NavigateToPose.Result()
            time.sleep(0.02)
        try:
            if goal_handle.is_active:
                goal_handle.canceled()
        except Exception:
            pass
        return NavigateToPose.Result()


def main():
    rclpy.init()
    node = StationaryNavMock()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop.set()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
