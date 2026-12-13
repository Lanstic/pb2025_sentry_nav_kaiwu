"""URDF-driven planar omni kinematics. No wheel slip, ideal localization."""
import math
import time
from model import WHEELS, geometry

import numpy as np
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


class Plant(Node):
    topics = ['cmd_vel_controller', 'cmd_vel_nav2_result', 'cmd_vel_raw', 'cmd_vel']

    def __init__(self, model, gain, *, blocks=()):
        super().__init__('omni_plant')
        self.gain = gain
        self.projection, self.radii = geometry(model)
        self.inverse = np.linalg.pinv(self.projection)
        self.drive = self.projection.copy()
        # The legacy XY mixer uses unit signs in place of normalized projections.
        self.drive[:, :2] = np.sign(self.drive[:, :2])
        self.wheel_rad_s = np.zeros(4)
        self.angle = np.zeros(4)
        self.pos = np.array([-.36, 8.12, 0.])
        self.vel = np.zeros(3)
        self.tf = TransformBroadcaster(self)
        self.fixed = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'odom'
        tf.transform.rotation.w = 1.
        self.fixed.sendTransform(tf)
        self.odom = self.create_publisher(Odometry, 'odometry', 10)
        self.fb = self.create_publisher(Twist, 'serial/robot_motion', 10)
        self.joints = self.create_publisher(JointState, 'joint_states', 10)
        self.serial = self.create_publisher(JointState, 'serial/gimbal_joint_state', 10)
        self.grid = self.create_publisher(OccupancyGrid, 'map', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.origin.position.x = -6.
        grid.info.origin.position.y = -6. if blocks else 2.
        grid.info.origin.orientation.w = 1.
        grid.info.resolution = .05
        grid.info.width = grid.info.height = 240
        data = np.zeros((240, 240), dtype=np.int8)
        data[[0, -1], :] = data[:, [0, -1]] = 100
        for block in blocks:
            x0, y0, x1, y1 = (round((v+6.)/.05) for v in block)
            data[y0:y1, x0:x1] = 100
        grid.data = data.flatten().tolist()
        self.grid.publish(grid)
        self.commands = {topic: np.zeros(3) for topic in self.topics}
        self.endpoint = None
        self.create_subscription(Path, 'plan', self.plan, 10)
        for topic in self.topics:
            self.create_subscription(Twist, topic, lambda m, t=topic: self.receive(t, m), 10)
        self.last = time.monotonic()
        self.create_timer(.01, self.step)
        self.create_timer(.02, self.feedback)
        self.create_timer(.05, self.localize)

    def plan(self, path):
        if path.poses:
            p = path.poses[-1].pose.position
            self.endpoint = np.array([p.x, p.y])

    def receive(self, topic, msg):
        self.commands[topic] = np.array([msg.linear.x, msg.linear.y, msg.angular.z])

    def step(self):
        now = time.monotonic()
        dt = now - self.last
        self.last = now
        target = self.drive @ self.commands['cmd_vel'] * self.gain / self.radii
        self.wheel_rad_s += (target - self.wheel_rad_s) * (1 - math.exp(-dt / .113))
        self.angle += self.wheel_rad_s * dt
        self.vel = self.inverse @ (self.wheel_rad_s * self.radii)
        c, s = math.cos(self.pos[2]), math.sin(self.pos[2])
        self.pos += np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ self.vel * dt

    def twist(self):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, self.vel)
        return msg

    def feedback(self):
        self.fb.publish(self.twist())
        j = JointState()
        j.header.stamp = self.get_clock().now().to_msg()
        j.name = ['gimbal_yaw_odom_joint', 'gimbal_yaw_joint']
        j.position = [0., float(self.pos[2])]
        self.serial.publish(j)
        j.name = j.name[:1] + [name+'_wheel_joint' for name in WHEELS] + ['gimbal_pitch_joint']
        j.position = [0.] + self.angle.tolist() + [0.]
        self.joints.publish(j)

    def localize(self):
        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id = 'odom'
        od.child_frame_id = 'gimbal_yaw'
        p = od.pose.pose
        p.position.x, p.position.y = map(float, self.pos[:2])
        p.position.z = .20
        p.orientation.z = math.sin(self.pos[2]/2)
        p.orientation.w = math.cos(self.pos[2]/2)
        od.twist.twist = self.twist()
        tf = TransformStamped()
        tf.header = od.header
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = p.position.x
        tf.transform.translation.y = p.position.y
        tf.transform.rotation = p.orientation
        self.publish_pose(od, tf)

    def publish_pose(self, od, tf):
        self.odom.publish(od)
        self.tf.sendTransform(tf)
