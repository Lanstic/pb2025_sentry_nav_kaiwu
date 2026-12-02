"""Multi-waypoint patrol that drives Nav2 by *publishing* goals on /goal_pose.

Why a topic instead of an action
--------------------------------
Nav2's ``bt_navigator`` subscribes to ``/goal_pose`` (the same topic RViz's
"2D Goal Pose" tool publishes on), so a patrol can be driven without an action
client. Completion is observed (not called) on
``/navigate_to_pose/_action/status``, with a TF-distance fallback in case the
status stream is missed.

Waypoint file format (produced by the waypoint_editor RViz plugin)
------------------------------------------------------------------
    id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command

``command`` may contain several comma separated tokens:
    wait:<seconds>   dwell after reaching this waypoint
    skip             do not visit this waypoint at all
"""

import math
import os
import time
from dataclasses import dataclass
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration as RclDuration

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

import tf2_ros


@dataclass
class Waypoint:
    index: int
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float
    command: str = ""
    dwell: float = 0.0
    skip: bool = False


def parse_command(cmd: str, default_dwell: float):
    dwell = default_dwell
    skip = False
    for token in cmd.replace(";", ",").split(","):
        t = token.strip().lower()
        if not t:
            continue
        if t.startswith("wait:"):
            try:
                dwell = max(0.0, float(t.split(":", 1)[1]))
            except ValueError:
                pass
        elif t == "skip":
            skip = True
    return dwell, skip


def load_waypoints(path: str, default_dwell: float) -> List[Waypoint]:
    if not path or not os.path.isfile(path):
        return []
    out: List[Waypoint] = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            parts = [p.strip() for p in line.split(",")]
            if len(parts) < 8:
                continue
            try:
                idx = int(float(parts[0])) if parts[0] else len(out)
                nums = [float(parts[i]) for i in range(1, 8)]
            except ValueError:
                continue  # header line
            cmd = ",".join(parts[8:]) if len(parts) > 8 else ""
            dwell, skip = parse_command(cmd, default_dwell)
            out.append(Waypoint(idx, nums[0], nums[1], nums[2], nums[3], nums[4], nums[5], nums[6],
                                command=cmd, dwell=dwell, skip=skip))
    return out


class PatrolState:
    IDLE = "IDLE"
    WAIT_ACTIVE = "WAIT_ACTIVE"
    RUNNING = "RUNNING"
    DWELL = "DWELL"
    DONE = "DONE"


class WaypointPatrol(Node):
    def __init__(self) -> None:
        super().__init__("waypoint_patrol")
        self.declare_parameter("waypoint_file", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("loop", True)
        self.declare_parameter("dwell_time", 0.0)
        self.declare_parameter("goal_timeout", 60.0)
        self.declare_parameter("accept_timeout", 6.0)
        self.declare_parameter("reached_radius", 0.35)
        self.declare_parameter("retry", 1)
        self.declare_parameter("autostart", False)
        self.declare_parameter("publish_cooldown", 0.6)
        self.declare_parameter("status_period", 2.0)
        self.declare_parameter("base_frame", "base_footprint")

        self._file = str(self.get_parameter("waypoint_file").value)
        self._frame = str(self.get_parameter("frame_id").value)
        self._loop = bool(self.get_parameter("loop").value)
        self._default_dwell = float(self.get_parameter("dwell_time").value)
        self._goal_timeout = float(self.get_parameter("goal_timeout").value)
        self._accept_timeout = float(self.get_parameter("accept_timeout").value)
        self._reached_radius = float(self.get_parameter("reached_radius").value)
        self._retry = int(self.get_parameter("retry").value)
        self._cooldown = float(self.get_parameter("publish_cooldown").value)
        self._base_frame = str(self.get_parameter("base_frame").value)

        self._waypoints: List[Waypoint] = load_waypoints(self._file, self._default_dwell)
        self._idx = 0
        self._retries = 0
        self._state = PatrolState.IDLE
        self._running = False
        self._paused = False
        self._goal_id: Optional[str] = None
        self._t_state = time.monotonic()
        self._t_publish = 0.0
        self._publish_stamp_ns = 0
        self._near_since: Optional[float] = None
        self._pending_next_at = 0.0

        self._goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self._status_pub = self.create_publisher(String, "/patrol_status", 10)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                 self._on_status, 10)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self.create_service(Trigger, "start_patrol", self._srv_start)
        self.create_service(Trigger, "stop_patrol", self._srv_stop)
        self.create_service(Trigger, "pause_patrol", self._srv_pause)
        self.create_service(Trigger, "reload_waypoints", self._srv_reload)

        self.create_timer(0.2, self._tick)
        period = max(0.2, float(self.get_parameter("status_period").value))
        self.create_timer(period, self._publish_status)

        usable = [w for w in self._waypoints if not w.skip]
        self.get_logger().info(
            "loaded %d waypoints (%d usable) from '%s'" % (len(self._waypoints), len(usable), self._file))
        if self._waypoints:
            self._log_plan()

        if bool(self.get_parameter("autostart").value) and usable:
            self._start()

    # ------------------------------------------------------------------ helpers
    def _log_plan(self) -> None:
        for i, w in enumerate(self._waypoints):
            self.get_logger().info(
                "  wp%02d (%.2f, %.2f) cmd='%s'%s" % (i, w.x, w.y, w.command,
                                                      "  [skip]" if w.skip else ""))

    def _usable(self) -> List[Waypoint]:
        return [w for w in self._waypoints if not w.skip]

    def _current(self) -> Optional[Waypoint]:
        usable = self._usable()
        if not usable:
            return None
        return usable[self._idx % len(usable)]

    def _set_state(self, state: str) -> None:
        self._state = state
        self._t_state = time.monotonic()

    # ---------------------------------------------------------------- lifecycle
    def _start(self) -> bool:
        if not self._usable():
            self.get_logger().warn("no usable waypoints, nothing to patrol")
            return False
        self._idx = 0
        self._retries = 0
        self._running = True
        self._paused = False
        self._goal_id = None
        self._near_since = None
        self._set_state(PatrolState.IDLE)
        self.get_logger().info("patrol started with %d waypoints" % len(self._usable()))
        return True

    def _srv_start(self, _req, resp):
        ok = self._start()
        resp.success = ok
        resp.message = "patrol started" if ok else "no usable waypoints"
        return resp

    def _srv_stop(self, _req, resp):
        self._running = False
        self._paused = False
        self._set_state(PatrolState.IDLE)
        self.get_logger().info("patrol stopped")
        resp.success = True
        resp.message = "patrol stopped"
        return resp

    def _srv_pause(self, _req, resp):
        if not self._running:
            resp.success = False
            resp.message = "patrol is not running"
            return resp
        self._paused = not self._paused
        self.get_logger().info("patrol %s" % ("paused" if self._paused else "resumed"))
        resp.success = True
        resp.message = "paused" if self._paused else "resumed"
        return resp

    def _srv_reload(self, _req, resp):
        self._waypoints = load_waypoints(self._file, self._default_dwell)
        self._idx = 0
        self._log_plan()
        resp.success = bool(self._waypoints)
        resp.message = "loaded %d waypoints" % len(self._waypoints)
        return resp

    # -------------------------------------------------------------------- logic
    def _publish_goal(self, wp: Waypoint) -> None:
        msg = PoseStamped()
        msg.header.frame_id = self._frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = wp.x
        msg.pose.position.y = wp.y
        msg.pose.position.z = wp.z
        msg.pose.orientation.x = wp.qx
        msg.pose.orientation.y = wp.qy
        msg.pose.orientation.z = wp.qz
        msg.pose.orientation.w = wp.qw
        self._goal_pub.publish(msg)
        self._t_publish = time.monotonic()
        self._publish_stamp_ns = self.get_clock().now().nanoseconds
        self._goal_id = None
        self._near_since = None
        self._set_state(PatrolState.WAIT_ACTIVE)
        self.get_logger().info("-> goal wp%02d (%.2f, %.2f)" % (self._idx, wp.x, wp.y))

    def _advance(self, reason: str) -> None:
        wp = self._current()
        dwell = wp.dwell if wp else 0.0
        self._retries = 0
        if dwell > 0.0:
            self._set_state(PatrolState.DWELL)
            self.get_logger().info("reached (%s), dwelling %.1fs" % (reason, dwell))
        else:
            self._next(reason, delay=0.0)

    def _next(self, reason: str, delay: float = 0.0) -> None:
        usable = self._usable()
        if not usable:
            self._running = False
            return
        self._idx += 1
        if self._idx >= len(usable):
            if self._loop:
                self._idx = 0
                self.get_logger().info("patrol loop restart")
            else:
                self._running = False
                self._set_state(PatrolState.DONE)
                self.get_logger().info("patrol finished (%s)" % reason)
                return
        self._set_state(PatrolState.IDLE)
        if delay > 0.0:
            self._pending_next_at = time.monotonic() + delay
        else:
            self._pending_next_at = time.monotonic()

    def _fail(self, reason: str) -> None:
        wp = self._current()
        self._retries += 1
        if self._retries <= self._retry:
            self.get_logger().warn("waypoint failed (%s), retry %d/%d"
                                   % (reason, self._retries, self._retry))
            self._set_state(PatrolState.IDLE)
            self._pending_next_at = time.monotonic()
        else:
            self.get_logger().error("waypoint failed (%s), retry exhausted -> skip" % reason)
            self._retries = 0
            self._next("skip after failure")

    def _on_status(self, msg: GoalStatusArray) -> None:
        if not self._running:
            return
        for st in msg.status_list:
            stamp_ns = st.goal_info.stamp.sec * 1000000000 + st.goal_info.stamp.nanosec
            # 忽略“本次目标发布之前”的历史状态（GoalStatusArray 会保留旧目标）
            if stamp_ns + 1000000000 < self._publish_stamp_ns:
                continue
            code = st.status
            gid = bytes(st.goal_info.goal_id.uuid).hex()
            if code in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                if self._state == PatrolState.WAIT_ACTIVE:
                    self._goal_id = gid
                    self._set_state(PatrolState.RUNNING)
                    self.get_logger().info("goal accepted by Nav2 (id %s)" % gid[:8])
                continue
            if code not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                            GoalStatus.STATUS_CANCELED):
                continue
            if self._goal_id is None or gid != self._goal_id:
                continue  # 不是本次目标的结果
            if self._state not in (PatrolState.WAIT_ACTIVE, PatrolState.RUNNING):
                continue  # 已处理（TF 兜底可能先判定到达）
            if code == GoalStatus.STATUS_SUCCEEDED:
                self._advance("status SUCCEEDED")
            else:
                self._fail("status %d" % code)
            return

    def _distance_to(self, wp: Waypoint) -> Optional[float]:
        try:
            tf = self._tf_buffer.lookup_transform(self._frame, self._base_frame,
                                                  rclpy.time.Time(), RclDuration(seconds=0.2))
        except Exception:
            return None
        dx = tf.transform.translation.x - wp.x
        dy = tf.transform.translation.y - wp.y
        return math.hypot(dx, dy)

    def _tick(self) -> None:
        if not self._running or self._paused:
            return
        wp = self._current()
        if wp is None:
            self._running = False
            return

        if self._state == PatrolState.IDLE:
            if time.monotonic() >= self._pending_next_at:
                self._publish_goal(wp)
            return

        if self._state == PatrolState.DWELL:
            if time.monotonic() - self._t_state >= wp.dwell:
                self._next("dwell done")
            return

        if self._state in (PatrolState.WAIT_ACTIVE, PatrolState.RUNNING):
            # TF-distance fallback: catch a missed status stream
            dist = self._distance_to(wp)
            if dist is not None and dist <= self._reached_radius:
                if self._near_since is None:
                    self._near_since = time.monotonic()
                elif time.monotonic() - self._near_since > 1.0:
                    self._advance("reached by TF")
                    return
            else:
                self._near_since = None

            if self._state == PatrolState.WAIT_ACTIVE and \
                    time.monotonic() - self._t_publish > self._accept_timeout:
                self._fail("not accepted in %.0fs" % self._accept_timeout)
                return
            if time.monotonic() - self._t_publish > self._goal_timeout:
                self._fail("timeout %.0fs" % self._goal_timeout)

    def _publish_status(self) -> None:
        wp = self._current()
        usable = self._usable()
        if wp is None:
            text = "idle; no waypoints"
        else:
            dist = self._distance_to(wp)
            text = "state=%s running=%s paused=%s idx=%d/%d wp=(%.2f,%.2f) cmd='%s' dist=%s" % (
                self._state, self._running, self._paused, self._idx, len(usable),
                wp.x, wp.y, wp.command, ("%.2f" % dist) if dist is not None else "n/a")
        self._status_pub.publish(String(data=text))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaypointPatrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
