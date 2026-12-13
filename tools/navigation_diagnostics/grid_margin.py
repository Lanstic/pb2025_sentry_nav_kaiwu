#!/usr/bin/env python3
"""Add unknown cells to the global costmap input without changing SLAM's map."""
from array import array
from copy import deepcopy
import math

import numpy as np


def pad_grid(msg, margin_m=1.0):
    info = msg.info
    w, h, res = info.width, info.height, info.resolution
    if not (w and h and math.isfinite(res) and res > 0 and
            math.isfinite(margin_m) and margin_m >= 0 and len(msg.data) == w * h):
        raise ValueError("invalid grid size or resolution")
    q = info.origin.orientation
    if (abs(q.x) + abs(q.y) > 1e-6 or
            not math.isclose(q.z*q.z + q.w*q.w, 1, abs_tol=1e-5)):
        raise ValueError("expected a planar grid orientation")
    n = math.ceil(margin_m / res)
    grid = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
    padded = np.pad(grid, n, mode='constant', constant_values=-1)
    out = type(msg)()
    out.header = deepcopy(msg.header)
    out.info = deepcopy(info)
    out.info.width, out.info.height = w + 2*n, h + 2*n
    c, s = q.w*q.w - q.z*q.z, 2*q.z*q.w
    out.info.origin.position.x -= n * res * (c - s)
    out.info.origin.position.y -= n * res * (s + c)
    out.data = array('b', padded.tobytes())
    return out


def main():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import QoSProfile, DurabilityPolicy

    rclpy.init()
    node = rclpy.create_node('global_grid_margin')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(OccupancyGrid, 'global_grid_input', qos)
    node.create_subscription(OccupancyGrid, 'map', lambda m: pub.publish(pad_grid(m)), qos)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
