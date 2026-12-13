"""Validate axis-aligned global map bounds. Never infer free space from bounds."""
import math


class MapPreflight:
    def __init__(self):
        self.extent = None
        self.last = None
        self.reason = 'missing full grid'

    def _accept(self, msg, now):
        h = msg.header
        t = h.stamp.sec + h.stamp.nanosec * 1e-9
        if (h.frame_id != 'map' or not math.isfinite(t) or not math.isfinite(now)
                or t <= 0 or t > now + .01 or (self.last is not None and t < self.last)):
            self.extent = None
            self.reason = 'invalid grid frame or stamp'
            return False
        self.last = t
        self.received = now
        return True

    def full(self, msg, now):
        self.extent = None
        self.reason = 'invalid full grid'
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        w, h, scale = info.width, info.height, info.resolution
        if (w <= 0 or h <= 0 or len(msg.data) != w*h or scale <= 0
                or not all(map(math.isfinite, (p.x, p.y, scale, q.x, q.y, q.z, q.w)))
                or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w)-1)) > 1e-6):
            return
        if self._accept(msg, now):
            self.width, self.height = w, h
            self.extent = (p.x, p.y, p.x + w*scale, p.y + h*scale)

    def update(self, msg, now):
        if self.extent is None:
            return
        if (min(msg.x, msg.y) < 0 or min(msg.width, msg.height) <= 0
                or msg.x + msg.width > self.width or msg.y + msg.height > self.height
                or len(msg.data) != msg.width * msg.height):
            self.extent = None
            self.reason = 'invalid update, need full grid'
            return
        self._accept(msg, now)

    def bounds(self, now):
        if self.extent is None:
            raise RuntimeError(self.reason)
        if not all(-.01 <= now-t < 4. for t in (self.last, self.received)):
            raise RuntimeError('stale grid')
        return self.extent


def subscribe_global(node):
    """Check metadata and freshness only. This is not a collision checker."""
    import time
    from map_msgs.msg import OccupancyGridUpdate
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

    grid = MapPreflight()
    node.create_subscription(
        OccupancyGrid, '/global_costmap/costmap',
        lambda msg: grid.full(msg, time.time()),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(
        OccupancyGridUpdate, '/global_costmap/costmap_updates',
        lambda msg: grid.update(msg, time.time()), qos_profile_sensor_data)
    return grid
