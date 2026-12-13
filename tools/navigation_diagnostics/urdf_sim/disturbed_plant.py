"""Stamped odometry, TF and horizontal lidar samples, separate from truth."""
import math
import time

import numpy as np
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

from disturbance import Delay, UNIT, noise, rays
from plant import Plant


class DisturbedPlant(Plant):
    def __init__(self, model, obstacles, faults, seed):
        super().__init__(model, .97, blocks=obstacles)
        self.pos[:] = 0.
        self.seed, self.faults, self.blocks = seed, faults, obstacles
        self.sequence = 0
        self.queue = Delay()
        self.lags = {}
        self.first_plan = None
        self.stats = (0, 0)
        self.cloud = self.create_publisher(PointCloud2, 'sim_cloud', 5)
        self.create_timer(.002, lambda: self.queue.flush(time.monotonic()))
        self.mount = None
        self.create_timer(.100, self.scan)

    def plan(self, path):
        super().plan(path)
        if self.first_plan is None and len(path.poses) >= 2 and path.header.frame_id == 'map':
            self.first_plan = np.array([[m.pose.position.x, m.pose.position.y] for m in path.poses])

    def deliver(self, kind, msg, callback):
        now = self.get_clock().now().nanoseconds
        stamp = msg.header.stamp
        self.lags[kind] = (now-stamp.sec*10**9-stamp.nanosec)*1e-6
        callback(msg)

    def publish_pose(self, od, tf):
        dx, dy, dyaw = noise(self.seed, self.sequence, self.faults)
        self.sequence += 1
        p = od.pose.pose
        p.position.x += dx
        p.position.y += dy
        p.orientation.z = math.sin((self.pos[2]+dyaw)/2)
        p.orientation.w = math.cos((self.pos[2]+dyaw)/2)
        tf.transform.translation.x = p.position.x
        tf.transform.translation.y = p.position.y
        tf.transform.rotation = p.orientation
        now = time.monotonic()
        self.queue.send(now, self.faults.odom_ms,
                        lambda m: self.deliver('odom', m, self.odom.publish), od)
        self.queue.send(now, self.faults.tf_ms,
                        lambda m: self.deliver('tf', m, self.tf.sendTransform), tf)

    def scan(self):
        if self.mount is None:
            return
        hdr = Header(frame_id='livox_physical', stamp=self.get_clock().now().to_msg())
        mount, offset = self.mount
        body = Rotation.from_euler('z', self.pos[2]).as_matrix()
        origin = self.pos[:2] + (body @ offset)[:2]
        ranges = rays(origin, self.blocks)
        # Convert world horizontal rays into the tilted physical scanner frame.
        local = UNIT @ (body @ mount)[:2, :]
        elevation = np.degrees(np.arcsin(np.clip(local[:, 2], -1., 1.)))
        possible = (ranges >= .10) & (ranges <= 3.)
        visible = possible & (elevation >= -7.) & (elevation <= 52.)
        self.stats = (int(possible.sum()), int(visible.sum()))
        points = (local[visible]*ranges[visible, None]).astype('float32')
        msg = create_cloud_xyz32(hdr, points)
        self.queue.send(time.monotonic(), self.faults.cloud_ms,
                        lambda m: self.deliver('cloud', m, self.cloud.publish), msg)
