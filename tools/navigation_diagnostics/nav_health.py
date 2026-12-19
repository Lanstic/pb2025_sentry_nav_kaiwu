"""Read-only startup and status probe. This does not certify path clearance."""
import argparse
from collections import Counter, deque
import json
import math
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.srv import GetCostmap
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Window:
    """Discard the whole qualification window on gaps or stale sensor data."""
    def __init__(self):
        self.samples = deque(maxlen=20)
        self.resets = Counter()
        self.last_stamp = self.last_delay_ms = None

    def reject(self, reason):
        self.resets[reason] += 1
        self.samples.clear()

    def report(self, now):
        age = None if self.last_stamp is None else round(1000*(now-self.last_stamp), 2)
        return dict(window=len(self.samples), resets=dict(self.resets),
                    last_delay_ms=self.last_delay_ms, last_age_ms=age)

    def add(self, stamp, received):
        self.last_stamp = stamp
        self.last_delay_ms = round(1000*(received-stamp), 2)
        if self.samples:
            dt = stamp - self.samples[-1]
            if not 0 < dt <= .125:
                self.reject('gap' if dt > .125 else 'duplicate' if dt == 0 else 'backwards')
        if -.01 <= received - stamp <= .125:
            self.samples.append(stamp)
        else:
            self.reject('future' if received < stamp else 'stale')

    def ready(self, now):
        return len(self.samples) == 20 and -.01 <= now - self.samples[-1] <= .125

    def hz(self):
        if len(self.samples) < 2:
            return 0.
        return round((len(self.samples)-1)/(self.samples[-1]-self.samples[0]), 2)


def owners_ok(names, startup):
    return names == ([] if startup else ['chassis_drive'])


def probe(node, startup, timeout=18.):
    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    odom, scan = Window(), Window()
    grid = None

    def on_map(msg):
        nonlocal grid
        i = msg.info
        if (msg.header.frame_id == 'map' and i.resolution > 0 and
                i.width*i.height == len(msg.data) > 0):
            grid = (i.width, i.height)
        else:
            grid = None

    def on_odom(msg):
        p = msg.pose.pose.position
        if msg.header.frame_id == 'odom' and math.isfinite(p.x) and math.isfinite(p.y):
            odom.add(seconds(msg.header.stamp), now())
        else:
            odom.reject('invalid')

    def on_scan(msg):
        if msg.header.frame_id == 'base_footprint' and any(
                msg.range_min <= r <= msg.range_max for r in msg.ranges):
            scan.add(seconds(msg.header.stamp), now())
        else:
            scan.reject('invalid')

    node.create_subscription(Odometry, '/odometry', on_odom, qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/obstacle_scan', on_scan, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/map', on_map,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    buf = Buffer()
    listener = TransformListener(buf, node)
    services = {name: (node.create_client(GetState, '/'+name+'/get_state'), GetState.Request)
                for name in ('controller_server', 'planner_server', 'bt_navigator')}
    for name in ('local_costmap', 'global_costmap'):
        services[name] = (node.create_client(GetCostmap, '/'+name+'/get_costmap'),
                          GetCostmap.Request)
    pending, success = {}, {}
    deadline = time.monotonic()+timeout
    report = {}
    last_tf = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        tick = time.monotonic()
        for name, (client, request) in services.items():
            future = pending.get(name)
            if future is not None:
                if not future.done():
                    continue
                result = pending.pop(name).result()
                if request is GetState.Request:
                    valid = result.current_state.id == State.PRIMARY_STATE_ACTIVE
                else:
                    m = result.map.metadata
                    expected = 'map' if name == 'global_costmap' else 'odom'
                    valid = (result.map.header.frame_id == expected and m.resolution > 0 and
                             m.size_x*m.size_y == len(result.map.data) > 0)
                if valid:
                    success[name] = tick
                else:
                    success.pop(name, None)
            if tick-success.get(name, -math.inf) > 1.5 and client.service_is_ready():
                pending[name] = client.call_async(request())
        if not (grid and odom.ready(now()) and scan.ready(now())):
            continue
        if any(tick-success.get(name, -math.inf) > 3. for name in services):
            continue
        try:
            pose = buf.lookup_transform('map', 'front_mid360', Time())
            joint = buf.lookup_transform('base_footprint', 'gimbal_yaw', Time())
        except TransformException as error:
            last_tf = dict(error=str(error))
            continue
        age = now()-seconds(pose.header.stamp)
        joint_age = now()-seconds(joint.header.stamp)
        last_tf = dict(tf_ms=round(age*1000, 2), joint_ms=round(joint_age*1000, 2))
        if not (-.01 <= age <= .125 and -.01 <= joint_age <= .1):
            continue
        names = [p.node_name for p in node.get_publishers_info_by_topic('/cmd_vel')]
        report = dict(odom_hz=odom.hz(), scan_hz=scan.hz(), map_size=grid,
                      tf_ms=round(age*1000, 2), joint_ms=round(joint_age*1000, 2),
                      cmd_publishers=names)
        if owners_ok(names, startup):
            return dict(ok=True, **report)
        if startup:
            break
    when = now()
    sources = {topic: sorted(p.node_name for p in node.get_publishers_info_by_topic(topic))
               for topic in ('/odometry', '/obstacle_scan', '/registered_scan')}
    return dict(ok=False, map_ready=bool(grid), odom_ready=odom.ready(when),
                scan_ready=scan.ready(when), missing_services=sorted(services.keys()-success.keys()),
                stale_services=sorted(k for k, t in success.items() if time.monotonic()-t > 3.),
                odom=odom.report(when), scan=scan.report(when), publishers=sources, last_tf=last_tf,
                **report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--startup', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('nav_health')
    try:
        result = probe(node, args.startup)
        print(json.dumps(result), flush=True)
        return 0 if result['ok'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
