"""ROS topics are private to a unique namespace in a loopback-only DDS domain."""
import os
import signal
import struct
import subprocess
import time

import numpy as np
import rclpy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu

from scene import rotate, wrap, MOUNT

EPOCH = 100
POINT = np.dtype([('dt', '<u4'), ('xyz', '<f4', (3,)), ('r', 'u1'), ('tag', 'u1'),
                  ('line', 'u1'), ('pad', 'u1')])


def serialize(scan, k):
    dt, xyz, lines = scan
    msg = CustomMsg()
    msg.header.frame_id = 'front_mid360'
    msg.timebase = EPOCH*10**9+k*50000000
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(msg.timebase, 10**9)
    msg.point_num = len(dt)
    msg.points = [CustomPoint()]
    head = bytearray(serialize_message(msg)[:56])
    assert struct.unpack_from('<I', head, 52)[0] == 1
    struct.pack_into('<I', head, 52, len(dt))
    data = np.zeros(len(dt), dtype=POINT)
    data['dt'], data['xyz'], data['line'] = dt, xyz, lines
    data['r'], data['tag'] = 90, 16
    return bytes(head)+data.tobytes()[:-1]


class Lio:
    def __init__(self, exe, params, output):
        if os.getenv('ROS_LOCALHOST_ONLY') != '1' or not 180 <= int(os.environ['ROS_DOMAIN_ID']) <= 199:
            raise RuntimeError('Expected a private loopback-only simulation domain')
        rclpy.init()
        self.node = rclpy.create_node('wall_fixture')
        self.poses = []
        name = '/lab_'+str(os.getpid())
        self.imu = self.node.create_publisher(Imu, name+'/imu', 20)
        self.lidar = self.node.create_publisher(CustomMsg, name+'/scan', 10)
        self.node.create_subscription(Odometry, name+'/lio', self.receive, 50)
        args = [str(exe), '--ros-args', '-r', '__node:=point_lio', '--params-file', str(params)]
        for old, new in [('livox/lidar', 'scan'), ('livox/imu_rotated', 'imu'),
                         ('aft_mapped_to_init', 'lio'), ('cloud_registered', 'registered')]:
            args += ['-r', f'{old}:={name}/{new}']
        with (output/'lio.log').open('w') as log:
            self.proc = subprocess.Popen(args, stdout=log, stderr=log, cwd=output)
        self.omega = 0.
        self.prev_gyro = 0.

    def start(self):
        end = time.monotonic()+6
        while time.monotonic() < end:
            if self.imu.get_subscription_count() == self.lidar.get_subscription_count() == 1:
                return
            rclpy.spin_once(self.node, timeout_sec=.05)
        raise RuntimeError('Point-LIO discovery failed')

    def receive(self, m):
        t = m.header.stamp
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.poses.append(np.array([t.sec-EPOCH+t.nanosec*1e-9, p.x, p.y, yaw, p.z,
                                    max(abs(v) for v in m.pose.covariance)]))

    def observe(self, k, states, scan, rng, compensate=False):
        yaw = np.unwrap(states[:, 3])+states[:, 7]
        for i in range(1, 11):
            a = (states[i, 4:6]-states[i-1, 4:6])/.005
            ax, ay = rotate(*a, -yaw[i])
            w = wrap(yaw[i]-yaw[i-1])/.005
            alpha = (w-self.omega)/.005
            self.omega = w
            noise = rng.normal(size=6)*[.00537, .00441, .00332, .00157, .00108, .00176]
            imu = Imu()
            imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(
                EPOCH*10**9+(10*k+i)*5000000, 10**9)
            gyro = w+noise[5]
            ax -= alpha*MOUNT[1]
            ay -= w*w*MOUNT[1]
            if compensate:
                ax += (gyro-self.prev_gyro)/.005*MOUNT[1]
                ay += gyro*gyro*MOUNT[1]
            self.prev_gyro = gyro
            imu.linear_acceleration.x = float(ax/9.81+noise[0])
            imu.linear_acceleration.y = float(ay/9.81+noise[1])
            imu.linear_acceleration.z = float(1+noise[2])
            imu.angular_velocity.x, imu.angular_velocity.y = map(float, noise[3:5])
            imu.angular_velocity.z = float(gyro)
            self.imu.publish(imu)
            time.sleep(.0022)
        self.lidar.publish(serialize(scan, k))
        end = time.monotonic()+(.25 if self.poses else .025)
        while time.monotonic() < end:
            if self.proc.poll() is not None:
                raise RuntimeError(f'Point-LIO exited at scan {k}')
            rclpy.spin_once(self.node, timeout_sec=.004)
            if self.poses and self.poses[-1][0] > k*.05+.0001:
                return self.poses[-1]
        return None

    def close(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.node.destroy_node()
        rclpy.shutdown()
        if self.proc.returncode:
            raise RuntimeError(f'Point-LIO exit {self.proc.returncode}')
