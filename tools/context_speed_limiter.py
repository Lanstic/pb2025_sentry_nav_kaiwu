#!/usr/bin/env python3
"""Policy and safety speed limiter for Nav2 velocity commands.

The ROS node and the offline evaluator share policy inference and safety
limits. ROS imports stay inside the wrapper for offline tests.
"""
from dataclasses import dataclass, field
import math

import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter

LEVELS = (0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00)
POLICY_BINS = {
    'clearance': (0.4, 0.6, 0.85, 1.15, 1.5, 2.0, 2.5),
    'obstacle_distance': (0.55, 0.8, 1.1, 1.5, 2.0, 2.6, 3.5),
    'curvature': (0.25, 0.5, 0.9, 1.4, 2.2, 3.2),
    'goal_distance': (0.4, 0.8, 1.3, 2.0, 2.8, 3.4),
    'speed': (0.15, 0.4, 0.7, 1.0, 1.4, 1.7),
    'obstacle_lateral': (0.3, 0.5, 0.8, 1.1, 1.5, 2.0),
}


def _bin_index(value, bins):
    if not math.isfinite(value):
        return len(bins)
    return sum(1 for edge in bins if value > edge)


def policy_state_key(feature):
    """Discretize continuous context features for the tabular RL policy."""
    return '-'.join(str(_bin_index(float(getattr(feature, name)), bins))
                    for name, bins in (
                        ('clearance', POLICY_BINS['clearance']),
                        ('obstacle_distance', POLICY_BINS['obstacle_distance']),
                        ('curvature', POLICY_BINS['curvature']),
                        ('goal_distance', POLICY_BINS['goal_distance']),
                        ('speed', POLICY_BINS['speed']),
                        ('obstacle_lateral', POLICY_BINS['obstacle_lateral']),
                    ))


def terrain_obstacle_points(x, y, z, intensity, min_height=0.10, max_height=2.0):
    """Keep points encoding height above local ground from terrain_analysis.

    terrain_map intensity is height above the locally estimated ground (m).
    Floor residuals are close to zero; Nav2's IntensityVoxelLayer likewise
    ignores points below min_obstacle_intensity (0.1 m).
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    intensity = np.asarray(intensity, dtype=float)
    if x.shape != y.shape or x.shape != intensity.shape:
        return np.empty((0, 2), dtype=float)
    ok = (np.isfinite(x) & np.isfinite(y) & np.isfinite(intensity)
          & (intensity >= float(min_height))
          & (intensity <= float(max_height)))
    return np.column_stack((x[ok], y[ok]))


def pointcloud_xy_intensity(msg):
    """Decode x/y/intensity columns from a PointCloud2 message."""
    if (not getattr(msg, 'fields', None) or int(msg.point_step) < 16 or
            int(msg.width) * int(msg.height) <= 0):
        return None
    fields = {f.name: f for f in msg.fields}
    needed = ('x', 'y', 'z', 'intensity')
    if not all(name in fields for name in needed):
        return None
    if any(int(fields[name].offset) < 0 or
           int(fields[name].offset) + 4 > int(msg.point_step) or
           getattr(fields[name], 'datatype', 7) != 7 for name in needed):
        return None
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if raw.size == 0 or raw.size % int(msg.point_step):
        return None
    arr = raw.reshape(-1, int(msg.point_step))
    cols = {}
    for name in needed:
        offset = int(fields[name].offset)
        cols[name] = arr[:, offset:offset + 4].copy().view(np.float32).ravel()
    return cols['x'], cols['y'], cols['z'], cols['intensity']


def quantize_level(speed, levels=LEVELS):
    """Return the highest discrete level not exceeding speed."""
    if not math.isfinite(speed) or speed <= 0.0:
        return 0.0
    return max((float(v) for v in levels if v <= speed + 1e-9), default=0.0)


def q_softmax_target(q_values, levels, temperature=0.1):
    """Blend discrete speed levels into a continuous RL target speed."""
    q = np.asarray(q_values, dtype=float)
    levels = np.asarray(levels, dtype=float)
    if q.shape != levels.shape or len(levels) == 0:
        return 0.0
    if not np.all(np.isfinite(q)):
        return 0.0
    temp = float(temperature)
    if not math.isfinite(temp) or temp <= 0.0:
        return float(levels[int(np.argmax(q))])
    z = (q - float(np.max(q))) / temp
    weights = np.exp(np.clip(z, -700.0, 0.0))
    total = float(weights.sum())
    if not math.isfinite(total) or total <= 0.0:
        return float(levels[int(np.argmax(q))])
    return float(np.dot(weights / total, levels))


class SpeedPolicy:
    """Keep the original action table independent of continuous Q inference."""

    def __init__(self, payload, levels, continuous, temperature):
        self.levels = tuple(levels)
        self.temperature = float(temperature)
        self.actions = {} if continuous else {
            str(k): float(v) for k, v in payload.get('policy', {}).items()}
        self.targets = {}
        if not continuous:
            return
        if tuple(payload.get('levels', levels)) != self.levels:
            raise ValueError('Q action levels must match configured speed levels')
        if 'bins' in payload and {k: tuple(v) for k, v in payload['bins'].items()} != POLICY_BINS:
            raise ValueError('Q state bins must match configured feature bins')
        if not math.isfinite(self.temperature) or self.temperature <= 0:
            raise ValueError('continuous_target requires positive policy_temperature')
        for key, row in payload.get('q_values', {}).items():
            values = np.asarray(row, dtype=float)
            if values.shape != (len(levels),) or not np.all(np.isfinite(values)):
                raise ValueError(f'Invalid Q row for {key}')
            self.targets[key] = q_softmax_target(values, self.levels, self.temperature)
        if not self.targets:
            raise ValueError('continuous_target requires a policy with q_values')
        self.states = np.array([self._state(k) for k in self.targets])
        self.speeds = np.array(list(self.targets.values()))

    @staticmethod
    def _state(key):
        state = tuple(int(i) for i in key.split('-'))
        if (len(state) != len(POLICY_BINS) or '-'.join(map(str, state)) != key or
                any(i < 0 or i > len(bins) for i, bins in zip(state, POLICY_BINS.values()))):
            raise ValueError(f'Invalid speed policy state {key}')
        return state

    def lookup(self, key):
        if not self.targets:
            return self.actions.get(key), None, 'discrete' if key in self.actions else 'missing'
        if key in self.targets:
            return None, self.targets[key], 'exact'
        # For unseen states mix neighbouring softmax policies, not raw Q
        # magnitudes. One high-contrast row must not dominate distant bins.
        distance = np.abs(self.states - self._state(key)).sum(axis=1)
        nearby = distance <= distance.min() + 1
        speed = np.average(self.speeds[nearby], weights=1. / distance[nearby])
        return None, float(speed), 'nearest'


@dataclass
class SpeedFeatures:
    clearance: float = 99.0
    obstacle_distance: float = 99.0
    curvature: float = 0.0
    recovery: bool = False
    valid: bool = True
    speed: float = 0.0
    goal_distance: float = 99.0
    obstacle_lateral: float = 99.0


@dataclass
class SpeedLimiterCore:
    levels: tuple = LEVELS
    open_clearance: float = 1.5
    narrow_clearance: float = 0.6
    narrow_min_speed: float = 0.15
    obstacle_stop: float = 0.75
    obstacle_margin: float = 0.45
    obstacle_decel: float = 1.5
    lat_accel: float = 1.0
    recovery_level: float = 0.15
    upshift_hold_s: float = 0.5
    accel_rate: float = 1.0
    decel_rate: float = 2.0
    jerk_limit: float = 0.0
    lateral_warn_range: float = 0.0
    lateral_stop_clear: float = 0.35
    continuous: bool = False
    policy_floor_fraction: float = 0.0
    policy_target_tau: float = 0.0
    _filtered_policy: float = field(init=False, default=0.0)
    _policy_filter_init: bool = field(init=False, default=False)
    target_level: float = field(init=False, default=0.0)
    output_limit: float = field(init=False, default=0.0)
    _output_accel: float = field(init=False, default=0.0)
    _pending_level: float = field(init=False, default=0.0)
    _pending_since: float = field(init=False, default=None)
    _last_t: float = field(init=False, default=None)
    _initialized: bool = field(init=False, default=False)

    def _clearance_cap(self, clearance):
        if clearance <= self.narrow_clearance:
            return min(self.narrow_min_speed, self.levels[-1])
        if clearance >= self.open_clearance:
            return float(self.levels[-1])
        ratio = (clearance - self.narrow_clearance) / (
            self.open_clearance - self.narrow_clearance)
        return self.narrow_min_speed + ratio * (self.levels[-1] - self.narrow_min_speed)

    def _obstacle_cap(self, distance):
        if distance <= self.obstacle_stop:
            return 0.0
        # Anchor the braking envelope at obstacle_stop so the allowed speed
        # reaches zero continuously instead of jumping at the stop radius.
        return math.sqrt(max(
            0.0, 2.0 * self.obstacle_decel * (distance - self.obstacle_stop)))

    def _curve_cap(self, kappa):
        if not math.isfinite(kappa) or kappa <= 1e-6:
            return float(self.levels[-1])
        return math.sqrt(self.lat_accel / kappa)

    def _lateral_cap(self, lateral):
        warn = float(self.lateral_warn_range)
        if warn <= 0.0 or not math.isfinite(lateral) or lateral >= warn:
            return float(self.levels[-1])
        stop = float(self.lateral_stop_clear)
        if lateral <= stop:
            return 0.0
        return (float(self.levels[-1]) * (lateral - stop) / (warn - stop))

    def _jerk_step(self, delta, dt):
        """Reserve enough velocity change to ramp acceleration back to zero."""
        da = self.jerk_limit * dt
        # With n ticks of braking, sum(a - i*da, i=0..n-1) * dt
        # must fit in abs(delta). Solve for the largest feasible first a.
        ticks = max(1, math.ceil(math.sqrt(.25 + 2 * abs(delta) / (dt * da)) - .5))
        brake_accel = abs(delta) / (ticks * dt) + .5 * (ticks - 1) * da
        desired = max(-self.decel_rate, min(self.accel_rate,
                                           math.copysign(brake_accel, delta)))
        self._output_accel += max(-da, min(da, desired - self._output_accel))
        self.output_limit += self._output_accel * dt

    def step(self, now, feature, policy_level=None, policy_target=None):
        now = float(now)
        dt = 0.0 if self._last_t is None else max(0.0, now - self._last_t)
        self._last_t = now

        if not feature.valid:
            self.output_limit = 0.0
            self._output_accel = 0.0
            self.target_level = 0.0
            self._pending_level = 0.0
            self._pending_since = None
            self._filtered_policy = 0.0
            self._policy_filter_init = False
            return {
                'selected_level': 0.0,
                'target_speed': 0.0,
                'output_limit': 0.0,
                'reason': 'invalid',
                'caps': {},
            }

        # Preserve the legacy recovery bypass only for discrete mode.
        # Continuous targets must respect all four safety ceilings immediately.
        caps = {
            'clearance': (float('inf') if feature.recovery and self.continuous else
                          self._clearance_cap(float(feature.clearance))),
            'obstacle': (float('inf') if feature.recovery else
                         self._obstacle_cap(float(feature.obstacle_distance))),
            'curve': (float('inf') if feature.recovery and self.continuous else
                      self._curve_cap(float(feature.curvature))),
            'recovery': self.recovery_level if feature.recovery else float(self.levels[-1]),
        }
        if self.lateral_warn_range > 0.0:
            caps['lateral'] = (float('inf') if feature.recovery else
                               self._lateral_cap(float(feature.obstacle_lateral)))
        cap = min(caps.values())

        if self.continuous:
            if feature.recovery:
                # Recovery/escape commands are already collision-checked by
                # GoalApproachController / BackUpFreeSpace.  Do not let the RL
                # policy or proximity ceilings turn a decisive escape into a
                # crawl: use the configured recovery speed directly.
                target = max(0.0, min(float(self.recovery_level),
                                      float(self.levels[-1])))
                caps['recovery'] = target
                cap = target
                reason = 'recovery'
            else:
                desired = float(policy_target) if policy_target is not None else 0.0
                if not math.isfinite(desired):
                    desired = 0.0
                if self.policy_target_tau > 0.0 and dt > 0.0:
                    if not self._policy_filter_init:
                        self._filtered_policy = desired
                        self._policy_filter_init = True
                    else:
                        alpha = 1.0 - math.exp(-dt / self.policy_target_tau)
                        self._filtered_policy += alpha * (desired - self._filtered_policy)
                    desired = self._filtered_policy
                safe_cap = max(0.0, min(float(cap), float(self.levels[-1])))
                floor = 0.0
                if self.policy_floor_fraction > 0.0:
                    floor = min(safe_cap, max(0.0, float(self.policy_floor_fraction)) * safe_cap)
                target = min(max(desired, floor), safe_cap)
                reason = min(caps, key=caps.get) if safe_cap < desired else 'policy'
            self.target_level = target
            delta = target - self.output_limit
            if self.jerk_limit > 0.0 and dt > 0.0:
                self._jerk_step(delta, dt)
            else:
                rate = self.accel_rate if delta >= 0.0 else self.decel_rate
                step = rate * dt
                if abs(delta) <= step:
                    self.output_limit = target
                else:
                    self.output_limit += math.copysign(step, delta)
            if self.output_limit >= cap or self.output_limit <= 0.0:
                self.output_limit = max(0.0, min(self.output_limit, cap))
                self._output_accel = 0.0
            return {
                'selected_level': quantize_level(target, self.levels),
                'target_speed': target,
                'output_limit': self.output_limit,
                'reason': reason,
                'caps': caps,
            }

        rule_level = quantize_level(cap, self.levels)
        policy_used = False
        zero_fallback = False
        if policy_level is not None:
            level = quantize_level(float(policy_level) + 1e-9, self.levels)
            if level <= 0.0 and rule_level > 0.0:
                # A sparse tabular policy can select level 0 for an open
                # state; keep the rule safety envelope as a deadlock fallback.
                level = rule_level
                zero_fallback = True
            else:
                policy_used = True
        else:
            level = rule_level

        if not self._initialized:
            self._initialized = True
            self.target_level = level
            self._pending_level = level
            self._pending_since = None
        elif level > self.target_level:
            if self._pending_level != level:
                self._pending_level = level
                self._pending_since = now
            if (self._pending_since is not None and
                    now - self._pending_since >= self.upshift_hold_s):
                self.target_level = level
        else:
            self.target_level = level
            self._pending_level = level
            self._pending_since = None

        target = float(self.target_level)
        delta = target - self.output_limit
        rate = self.accel_rate if delta >= 0.0 else self.decel_rate
        step = rate * dt
        if abs(delta) <= step:
            self.output_limit = target
        else:
            self.output_limit += math.copysign(step, delta)

        # Obstacle braking envelope and recovery cap are hard limits; the
        # slow-variable caps (clearance/curvature) use the slew-limited value.
        hard_limit = min(caps['obstacle'], caps['recovery'])
        self.output_limit = min(self.output_limit, hard_limit)
        reason = ('policy' if policy_used else
                  'policy_zero_fallback' if zero_fallback else
                  min(caps, key=caps.get))
        return {
            'selected_level': self.target_level,
            'target_speed': target,
            'output_limit': self.output_limit,
            'reason': reason,
            'caps': caps,
        }

def build_clearance_grid(occupancy, resolution):
    occ = np.asarray(occupancy)
    # Unknown cells (-1) are unmapped space beyond the current sweep, not
    # physical walls. Only occupied cells (>=50) define narrow corridors.
    blocked = occ >= 50
    return distance_transform_edt(~blocked) * float(resolution)


def sample_clearance(grid, resolution, origin, x, y):
    ox, oy = float(origin[0]), float(origin[1])
    col = int(math.floor((float(x) - ox) / float(resolution)))
    row = int(math.floor((float(y) - oy) / float(resolution)))
    if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]):
        return 0.0
    return float(grid[row, col])


def clearance_at(occupancy, resolution, origin, x, y):
    """Return free-space clearance in metres; occupied/unknown cells block."""
    grid = build_clearance_grid(occupancy, resolution)
    return sample_clearance(grid, resolution, origin, x, y)


def nearest_corridor_obstacle(angles, ranges, heading=0.0, corridor_half_width=0.55):
    """Nearest obstacle in the forward corridor of a 2D scan.

    ``heading`` rotates the corridor relative to the scan frame (for example
    the local path tangent expressed in base_footprint).
    """
    best = float('inf')
    for angle, distance in zip(angles, ranges):
        if not math.isfinite(distance) or distance <= 0.0:
            continue
        a = float(angle) - float(heading)
        x = float(distance) * math.cos(a)
        y = float(distance) * math.sin(a)
        if x <= 1e-6 or abs(y) > corridor_half_width:
            continue
        best = min(best, float(distance))
    return best


def scan_obstacle_distance(scan, heading=0.0, corridor_half_width=0.55):
    if scan is None:
        return float('inf')
    count = len(scan.ranges)
    angles = [float(scan.angle_min) + i * float(scan.angle_increment)
              for i in range(count)]
    return nearest_corridor_obstacle(
        angles, scan.ranges, heading=heading, corridor_half_width=corridor_half_width)


def corridor_obstacle_from_points(points_xy, robot_xy, tangent_xy,
                                  corridor_half_width=0.55):
    """Nearest point in the forward corridor along a map-frame tangent."""
    tx, ty = float(tangent_xy[0]), float(tangent_xy[1])
    norm = math.hypot(tx, ty)
    if norm <= 1e-9:
        return float('inf')
    tx, ty = tx / norm, ty / norm
    pts = np.asarray(points_xy, dtype=float)
    if pts.ndim != 2 or pts.shape[0] == 0:
        return float('inf')
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    dx = pts[:, 0] - rx
    dy = pts[:, 1] - ry
    forward = dx * tx + dy * ty
    lateral = np.abs(-dx * ty + dy * tx)
    mask = (forward > 1e-6) & (lateral <= float(corridor_half_width))
    if not mask.any():
        return float('inf')
    return float(np.hypot(dx[mask], dy[mask]).min())


def _rotate_xy_by_quat(x, y, q):
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    vx, vy, vz = x, y, 0.0
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
    )


def path_corridor_obstacle(points_xy, robot_xy, path_xy,
                           corridor_half_width=0.55, max_distance=3.0):
    """Nearest obstacle ahead within a corridor around the planned path.

    Unlike a straight corridor along the current tangent, this follows the
    planned polyline, so once the planner bends the path around an obstacle
    the obstacle falls outside the corridor and no longer deadlocks motion.
    """
    pts = np.asarray(points_xy, dtype=float)
    path = np.asarray(path_xy, dtype=float)
    if pts.ndim != 2 or len(pts) == 0 or len(path) < 2:
        return float('inf')
    if path.ndim != 2 or path.shape[1] < 2:
        return float('inf')
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    near = np.hypot(pts[:, 0] - rx, pts[:, 1] - ry) <= float(max_distance) + float(corridor_half_width)
    if not near.any():
        return float('inf')
    pts = pts[near]
    dist_robot = np.hypot(pts[:, 0] - rx, pts[:, 1] - ry)
    max_d = float(max_distance)
    half = float(corridor_half_width)
    segments = np.diff(path[:, :2], axis=0)
    seg_len = np.hypot(segments[:, 0], segments[:, 1])
    valid = seg_len > 1e-6
    if not valid.any():
        return float('inf')
    cum_end = np.cumsum(np.where(valid, seg_len, 0.0))
    seg_start = np.r_[0.0, cum_end[:-1]]
    sel = valid & (seg_start < max_d)
    if not sel.any():
        return float('inf')
    starts = path[:-1][sel][:, :2]
    segs = segments[sel]
    lengths = seg_len[sel]
    cum = seg_start[sel]
    inv_len2 = 1.0 / (lengths * lengths)
    best = float('inf')
    # Bound the pairwise array size when the terrain cloud is unexpectedly dense.
    for start in range(0, len(pts), 512):
        chunk = pts[start:start + 512]
        rel_x = chunk[:, None, 0] - starts[None, :, 0]
        rel_y = chunk[:, None, 1] - starts[None, :, 1]
        dot = rel_x * segs[None, :, 0] + rel_y * segs[None, :, 1]
        t = np.clip(dot * inv_len2[None, :], 0.0, 1.0)
        proj_x = starts[None, :, 0] + t * segs[None, :, 0]
        proj_y = starts[None, :, 1] + t * segs[None, :, 1]
        lateral = np.hypot(chunk[:, None, 0] - proj_x,
                           chunk[:, None, 1] - proj_y)
        s = cum[None, :] + t * lengths[None, :]
        mask = (s > 1e-6) & (s <= max_d) & (lateral <= half)
        if mask.any():
            eligible = mask.any(axis=1)
            best = min(best, float(dist_robot[start:start + len(chunk)][eligible].min()))
    return best


def lateral_obstacle_from_points(points_xy, robot_xy, tangent_xy,
                                 max_forward=3.0):
    """Nearest lateral offset of dynamic obstacles in the forward half-plane."""
    tx, ty = float(tangent_xy[0]), float(tangent_xy[1])
    norm = math.hypot(tx, ty)
    if norm <= 1e-9:
        return float('inf')
    tx, ty = tx / norm, ty / norm
    pts = np.asarray(points_xy, dtype=float)
    if pts.ndim != 2 or pts.shape[0] == 0:
        return float('inf')
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    dx = pts[:, 0] - rx
    dy = pts[:, 1] - ry
    forward = dx * tx + dy * ty
    lateral = np.abs(-dx * ty + dy * tx)
    mask = (forward > 1e-6) & (forward <= float(max_forward))
    if not mask.any():
        return float('inf')
    return float(lateral[mask].min())


def path_curvature(path_xy, distance_ahead=1.2, spacing=0.20):
    """Maximum curvature magnitude in the forward window of a 2D path."""
    pts = np.asarray(path_xy, dtype=float)
    if len(pts) < 3:
        return 0.0
    steps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    keep = np.r_[True, steps > 1e-4]
    pts = pts[keep]
    if len(pts) < 3:
        return 0.0
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    cum = np.r_[0.0, np.cumsum(seg)]
    total = float(cum[-1])
    if total < spacing:
        return 0.0
    limit = min(total, max(float(distance_ahead), spacing * 2.0))
    samples = np.arange(0.0, limit + 1e-9, spacing)
    if len(samples) < 3:
        samples = np.linspace(0.0, limit, 3)
    xs = np.interp(samples, cum, pts[:, 0])
    ys = np.interp(samples, cum, pts[:, 1])
    resampled = np.column_stack((xs, ys))
    kappa = 0.0
    for i in range(1, len(resampled) - 1):
        a = resampled[i] - resampled[i - 1]
        b = resampled[i + 1] - resampled[i]
        la, lb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
        if la < 1e-6 or lb < 1e-6:
            continue
        cosang = max(-1.0, min(1.0, float(np.dot(a, b) / (la * lb))))
        angle = math.acos(cosang)
        kappa = max(kappa, angle / max(0.5 * (la + lb), 1e-3))
    return float(kappa)


def start_ros_node():
    import json
    import time

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, Float32
    from tf2_ros import Buffer, TransformListener
    try:
        from nav2_msgs.action._navigate_to_pose import NavigateToPose_FeedbackMessage
    except ImportError:
        NavigateToPose_FeedbackMessage = None

    class ContextSpeedLimiter(Node):
        def __init__(self):
            super().__init__('context_speed_limiter')
            self.declare_parameter('input_topic', '/cmd_vel_nav2_result')
            self.declare_parameter('output_topic', '/cmd_vel_speed_limited')
            self.declare_parameter('levels', list(LEVELS))
            self.declare_parameter('open_clearance', 1.5)
            self.declare_parameter('narrow_clearance', 0.6)
            self.declare_parameter('narrow_min_speed', 0.15)
            self.declare_parameter('obstacle_stop', 0.75)
            self.declare_parameter('obstacle_margin', 0.45)
            self.declare_parameter('obstacle_decel', 1.5)
            self.declare_parameter('lat_accel', 1.0)
            self.declare_parameter('recovery_level', 0.15)
            self.declare_parameter('upshift_hold_s', 0.5)
            self.declare_parameter('accel_rate', 1.0)
            self.declare_parameter('decel_rate', 2.0)
            self.declare_parameter('corridor_half_width', 0.55)
            self.declare_parameter('obstacle_corridor_half_width', 0.30)
            self.declare_parameter('lookahead', 1.2)
            self.declare_parameter('obstacle_cloud_topic', '/terrain_map')
            self.declare_parameter('near_cloud_topic', '/near_obstacle_cloud')
            self.declare_parameter('near_timeout', 0.5)
            self.declare_parameter('min_obstacle_radius', 0.0)
            self.declare_parameter('min_obstacle_height', 0.10)
            self.declare_parameter('max_obstacle_height', 2.0)
            self.declare_parameter('map_timeout', 2.0)
            self.declare_parameter('terrain_timeout', 0.75)
            self.declare_parameter('odom_timeout', 0.35)
            self.declare_parameter('cmd_timeout', 0.35)
            self.declare_parameter('recovery_hold_s', 1.5)
            self.declare_parameter('feedback_topic', '/navigate_to_pose/_action/feedback')
            self.declare_parameter('controller_escape_topic', '/inflation_escape_active')
            self.declare_parameter('controller_escape_hold_s', 0.3)
            self.declare_parameter('policy_file', '')
            self.declare_parameter('continuous_target', False)
            self.declare_parameter('policy_temperature', 0.1)
            self.declare_parameter('jerk_limit', 0.0)
            self.declare_parameter('lateral_warn_range', 0.0)
            self.declare_parameter('lateral_stop_clear', 0.35)
            self.declare_parameter('policy_floor_fraction', 0.0)
            self.declare_parameter('policy_target_tau', 0.0)
            self.declare_parameter('recovery_distance_base', 0.5)
            self.declare_parameter('recovery_reference_speed', 1.5)
            self.declare_parameter('recovery_min_scale', 0.25)
            self.declare_parameter('recovery_distance_topic', '/recommended_recovery_distance')
            self.declare_parameter('log_period', 0.5)

            p = self.get_parameter
            levels = tuple(float(v) for v in p('levels').value)
            self.core = SpeedLimiterCore(
                levels=levels,
                open_clearance=p('open_clearance').value,
                narrow_clearance=p('narrow_clearance').value,
                narrow_min_speed=p('narrow_min_speed').value,
                obstacle_stop=p('obstacle_stop').value,
                obstacle_margin=p('obstacle_margin').value,
                obstacle_decel=p('obstacle_decel').value,
                lat_accel=p('lat_accel').value,
                recovery_level=p('recovery_level').value,
                upshift_hold_s=p('upshift_hold_s').value,
                accel_rate=p('accel_rate').value,
                decel_rate=p('decel_rate').value,
                jerk_limit=p('jerk_limit').value,
                lateral_warn_range=p('lateral_warn_range').value,
                lateral_stop_clear=p('lateral_stop_clear').value,
                continuous=bool(p('continuous_target').value),
                policy_floor_fraction=float(p('policy_floor_fraction').value),
                policy_target_tau=float(p('policy_target_tau').value))
            self.levels = levels
            self.corridor_half_width = float(p('corridor_half_width').value)
            self.obstacle_corridor_half_width = float(
                p('obstacle_corridor_half_width').value)
            self.lookahead = float(p('lookahead').value)
            self.min_obstacle_height = float(p('min_obstacle_height').value)
            self.max_obstacle_height = float(p('max_obstacle_height').value)
            self.map_timeout = float(p('map_timeout').value)
            self.terrain_timeout = float(p('terrain_timeout').value)
            self.odom_timeout = float(p('odom_timeout').value)
            self.cmd_timeout = float(p('cmd_timeout').value)
            self.recovery_hold_s = float(p('recovery_hold_s').value)
            self.log_period = float(p('log_period').value)
            recovery_base = max(0.0, float(p('recovery_distance_base').value))
            recovery_ref = max(0.05, float(p('recovery_reference_speed').value))
            recovery_floor = max(0.05, min(1.0, float(p('recovery_min_scale').value)))
            max_level = max(levels) if levels else 0.0
            recovery_scale = max(recovery_floor, min(1.0, recovery_ref / max(max_level, recovery_ref)))
            self.recommended_recovery_distance = recovery_base * recovery_scale
            self.last_recovery_pub = 0.0

            self.cmd = None
            self.cmd_t = None
            self.obstacle_cloud = None
            self.obstacle_cloud_t = None
            self.near_cloud = None
            self.near_cloud_t = None
            self._cloud_cache = {}
            self.near_timeout = float(p('near_timeout').value)
            self.min_obstacle_radius = max(0.0, float(p('min_obstacle_radius').value))
            self.odom = None
            self.odom_t = None
            self.path = None
            self.path_t = None
            self.map_msg = None
            self.map_t = None
            self.clearance_grid = None
            self.static_blocked = None
            self.static_blocked_dilated = None
            self.map_dirty = False
            self.recovery_until = 0.0
            self.controller_escape_until = 0.0
            self.controller_escape_hold_s = float(
                p('controller_escape_hold_s').value)
            self.last_recoveries = 0
            self.last_log = 0.0
            payload = {}
            policy_path = str(p('policy_file').value)
            if policy_path:
                with open(policy_path, encoding='utf-8') as stream:
                    payload = json.load(stream)
            self.policy = SpeedPolicy(payload, levels, self.core.continuous,
                                      p('policy_temperature').value)
            if policy_path:
                self.get_logger().info(
                    f'Loaded speed policy {policy_path} with {len(self.policy.actions)} actions'
                    f' and {len(self.policy.targets)} active Q rows')

            map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Twist, p('input_topic').value,
                                     self.on_cmd, 10)
            terrain_qos = QoSProfile(depth=5,
                                     reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(PointCloud2, p('obstacle_cloud_topic').value,
                                     self.on_obstacle_cloud, terrain_qos)
            near_qos = QoSProfile(depth=5,
                                  reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(PointCloud2, p('near_cloud_topic').value,
                                     self.on_near_cloud, near_qos)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
            self.create_subscription(NavPath, '/plan', self.on_path, 10)
            self.create_subscription(Odometry, '/odometry', self.on_odom,
                                     qos_profile_sensor_data)
            if NavigateToPose_FeedbackMessage is not None:
                self.create_subscription(
                    NavigateToPose_FeedbackMessage,
                    p('feedback_topic').value, self.on_feedback, 10)
            self.create_subscription(
                Bool, p('controller_escape_topic').value,
                self.on_controller_escape, 10)
            self.pub = self.create_publisher(Twist, p('output_topic').value, 10)
            self.recovery_pub = self.create_publisher(
                Float32, p('recovery_distance_topic').value, 10)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_timer(0.05, self.on_timer)

        def on_cmd(self, msg):
            self.cmd = msg
            self.cmd_t = time.monotonic()

        def on_obstacle_cloud(self, msg):
            self.obstacle_cloud = msg
            self.obstacle_cloud_t = time.monotonic()

        def on_near_cloud(self, msg):
            self.near_cloud = msg
            self.near_cloud_t = time.monotonic()

        def on_odom(self, msg):
            self.odom = msg
            self.odom_t = time.monotonic()

        def on_path(self, msg):
            self.path = msg
            self.path_t = time.monotonic()

        def on_map(self, msg):
            self.map_msg = msg
            self.map_t = time.monotonic()
            self.map_dirty = True

        def on_feedback(self, msg):
            count = int(msg.feedback.number_of_recoveries)
            if count > self.last_recoveries:
                self.recovery_until = time.monotonic() + self.recovery_hold_s
            self.last_recoveries = count

        def on_controller_escape(self, msg):
            if bool(msg.data):
                self.controller_escape_until = (
                    time.monotonic() + self.controller_escape_hold_s)
            else:
                self.controller_escape_until = 0.0

        def _map_ready(self):
            if self.map_dirty and self.map_msg is not None:
                info = self.map_msg.info
                occupancy = np.asarray(self.map_msg.data, dtype=np.int8).reshape(
                    info.height, info.width)
                self.clearance_grid = build_clearance_grid(occupancy, info.resolution)
                self.static_blocked = occupancy >= 50
                self.static_blocked_dilated = maximum_filter(
                    self.static_blocked, size=5, mode='constant', cval=False)
                self.map_dirty = False

        def _robot_pose_map(self):
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            except Exception:
                return None
            t = tf.transform.translation
            return float(t.x), float(t.y)

        def _heading_in_base(self, tangent_map):
            try:
                tf = self.tf_buffer.lookup_transform('base_footprint', 'map', Time())
            except Exception:
                return 0.0
            q = tf.transform.rotation
            bx, by = _rotate_xy_by_quat(tangent_map[0], tangent_map[1], q)
            return math.atan2(by, bx)

        def _cloud_points_map(self, cloud):
            if cloud is None or self.map_msg is None or self.static_blocked_dilated is None:
                return None, None
            key = id(cloud)
            cached = self._cloud_cache.get(key)
            if cached is not None and cached[0] is cloud:
                points_xy = cached[1]
            else:
                decoded = pointcloud_xy_intensity(cloud)
                if decoded is None:
                    return None, None
                x, y, z, intensity = decoded
                points_xy = terrain_obstacle_points(
                    x, y, z, intensity, self.min_obstacle_height,
                    self.max_obstacle_height)
                # Only keep the most recent few message objects to bound memory.
                if len(self._cloud_cache) > 6:
                    self._cloud_cache.clear()
                self._cloud_cache[key] = (cloud, points_xy)
            if len(points_xy) == 0:
                return None, None
            try:
                tf = self.tf_buffer.lookup_transform(
                    'map', cloud.header.frame_id, Time())
            except Exception:
                return None, None
            q = tf.transform.rotation
            qx, qy, qz, qw = q.x, q.y, q.z, q.w
            vx, vy = points_xy[:, 0], points_xy[:, 1]
            tx = 2.0 * (qy * 0.0 - qz * vy)
            ty = 2.0 * (qz * vx - qx * 0.0)
            tz = 2.0 * (qx * vy - qy * vx)
            rx = vx + qw * tx + (qy * tz - qz * ty)
            ry = vy + qw * ty + (qz * tx - qx * tz)
            origin = tf.transform.translation
            mx = rx + origin.x
            my = ry + origin.y
            info = self.map_msg.info
            res = info.resolution
            ox, oy = info.origin.position.x, info.origin.position.y
            height, width = self.static_blocked_dilated.shape
            cols = np.floor((mx - ox) / res).astype(int)
            rows = np.floor((my - oy) / res).astype(int)
            inb = (rows >= 0) & (rows < height) & (cols >= 0) & (cols < width)
            if not inb.any():
                return None, q
            idx = np.flatnonzero(inb)
            # Ignore points on the prebuilt static map (walls and known prior
            # obstacles); they are handled by planning and static clearance.
            blocked = self.static_blocked_dilated[rows[idx], cols[idx]]
            idx = idx[~blocked]
            if len(idx) == 0:
                return None, q
            return np.column_stack((mx[idx], my[idx])), q

        def _map_cloud_obstacle(self, robot_xy, tangent_map, path_obstacle=None):
            clouds = [self.obstacle_cloud]
            if (self.near_cloud is not None and
                    time.monotonic() - self.near_cloud_t <= self.near_timeout):
                clouds.append(self.near_cloud)
            parts = []
            last_q = None
            for cloud in clouds:
                pts, q = self._cloud_points_map(cloud)
                if q is not None:
                    last_q = q
                if pts is not None and len(pts):
                    parts.append(pts)
            if not parts:
                return float('inf'), float('inf')
            points = np.vstack(parts)
            if self.min_obstacle_radius > 0.0:
                rr = np.hypot(points[:, 0] - robot_xy[0],
                              points[:, 1] - robot_xy[1])
                points = points[rr > self.min_obstacle_radius]
                if len(points) == 0:
                    return float('inf'), float('inf')
            if tangent_map is None and last_q is not None:
                tx, ty = _rotate_xy_by_quat(1.0, 0.0, last_q)
                tangent_map = (tx, ty)
            if tangent_map is None:
                return float('inf'), float('inf')
            if path_obstacle is not None and len(path_obstacle) >= 2:
                distance = path_corridor_obstacle(
                    points, robot_xy, path_obstacle,
                    self.obstacle_corridor_half_width, max_distance=3.0)
            else:
                distance = corridor_obstacle_from_points(
                    points, robot_xy, tangent_map,
                    self.obstacle_corridor_half_width)
            lateral = lateral_obstacle_from_points(
                points, robot_xy, tangent_map, max_forward=3.0)
            return distance, lateral
        def _path_window(self, robot_xy):
            if self.path is None or len(self.path.poses) < 2:
                return [], 0.0, None, 99.0, None
            pts = np.asarray([[p.pose.position.x, p.pose.position.y]
                              for p in self.path.poses], dtype=float)
            dist = np.hypot(pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1])
            idx = int(np.argmin(dist))
            ahead = [pts[idx]]
            total = 0.0
            for j in range(idx + 1, len(pts)):
                step = float(np.linalg.norm(pts[j] - pts[j - 1]))
                ahead.append(pts[j])
                total += step
                if total >= self.lookahead:
                    break
            obstacle_path = ahead
            if total < 3.0:
                obstacle_path = list(ahead)
                for j in range(len(ahead) + idx, len(pts)):
                    step = float(np.linalg.norm(pts[j] - pts[j - 1]))
                    obstacle_path.append(pts[j])
                    total += step
                    if total >= 3.0:
                        break
            remaining = float(np.linalg.norm(pts[idx] - np.asarray(robot_xy)))
            if idx + 1 < len(pts):
                remaining += float(np.linalg.norm(
                    np.diff(pts[idx:], axis=0), axis=1).sum())
            kappa = path_curvature(ahead, self.lookahead) if len(ahead) >= 3 else 0.0
            tangent = None
            if len(ahead) >= 2:
                d = ahead[-1] - ahead[0]
                n = float(np.linalg.norm(d))
                if n > 1e-6:
                    tangent = (float(d[0] / n), float(d[1] / n))
            return ahead, kappa, tangent, remaining, obstacle_path

        def on_timer(self):
            now = time.monotonic()
            if now - self.last_recovery_pub >= 0.1:
                msg = Float32()
                msg.data = float(self.recommended_recovery_distance)
                self.recovery_pub.publish(msg)
                self.last_recovery_pub = now
            self._map_ready()
            cmd_fresh = (self.cmd is not None and
                         now - self.cmd_t <= self.cmd_timeout)
            # Static map_server publishes /map once with transient_local
            # durability; map availability is not a periodic freshness gate.
            map_fresh = (self.map_msg is not None and
                         self.clearance_grid is not None)
            cloud_fresh = (self.obstacle_cloud is not None and
                           now - self.obstacle_cloud_t <= self.terrain_timeout)
            odom_fresh = (self.odom is not None and
                          now - self.odom_t <= self.odom_timeout)
            # When the controller has no active motion command, skip the
            # expensive cloud decoding / corridor search.  Publishing zero
            # and refreshing the stale-state machine keeps the idle navigation
            # stack well below its CPU budget on the Jetson.
            cmd_active = False
            if cmd_fresh:
                cmd_active = (math.hypot(float(self.cmd.linear.x),
                                        float(self.cmd.linear.y)) > 1e-4 or
                              abs(float(self.cmd.angular.z)) > 1e-4)
            if not cmd_active:
                decision = self.core.step(now, SpeedFeatures(valid=False))
                out = Twist()
                self.pub.publish(out)
                if now - self.last_log >= self.log_period:
                    self.last_log = now
                    payload = {
                        'selected_level': decision['selected_level'],
                        'target_speed': decision['target_speed'],
                        'output_limit': decision['output_limit'],
                        'policy_target': None,
                        'policy_source': None,
                        'reason': decision['reason'],
                        'valid': False,
                        'clearance': 99.0,
                        'obstacle_distance': 99.0,
                        'obstacle_lateral': 99.0,
                        'curvature': 0.0,
                        'goal_distance': 99.0,
                        'speed': 0.0,
                        'recovery': False,
                        'policy_key': None,
                        'cmd_speed': 0.0,
                    }
                    self.get_logger().info(json.dumps(payload))
                return
            feature = SpeedFeatures(valid=False)
            if cmd_fresh and map_fresh and cloud_fresh and odom_fresh:
                robot_xy = self._robot_pose_map()
                if robot_xy is not None:
                    info = self.map_msg.info
                    origin = (info.origin.position.x, info.origin.position.y)
                    res = info.resolution
                    ahead, kappa, tangent, remaining, obstacle_path = self._path_window(robot_xy)
                    clearance = sample_clearance(
                        self.clearance_grid, res, origin, robot_xy[0], robot_xy[1])
                    for px, py in ahead:
                        clearance = min(clearance, sample_clearance(
                            self.clearance_grid, res, origin, px, py))
                    obstacle, obstacle_lateral = self._map_cloud_obstacle(
                        robot_xy, tangent, obstacle_path)
                    speed_now = math.hypot(
                        float(self.odom.twist.twist.linear.x),
                        float(self.odom.twist.twist.linear.y))
                    feature = SpeedFeatures(
                        clearance=clearance,
                        obstacle_distance=obstacle,
                        curvature=kappa,
                        recovery=(now < self.recovery_until or
                                  now < self.controller_escape_until),
                        valid=True,
                        speed=speed_now,
                        goal_distance=remaining,
                        obstacle_lateral=(obstacle_lateral
                                          if self.core.lateral_warn_range > 0.0
                                          else 99.0))
            policy_level = None
            policy_target = None
            policy_key = None
            policy_source = None
            if feature.valid and (self.policy.actions or self.policy.targets):
                policy_key = policy_state_key(feature)
                policy_level, policy_target, policy_source = self.policy.lookup(policy_key)
            decision = self.core.step(
                now, feature, policy_level=policy_level,
                policy_target=policy_target)

            out = Twist()
            if cmd_fresh:
                vx, vy = float(self.cmd.linear.x), float(self.cmd.linear.y)
                speed = math.hypot(vx, vy)
                limit = max(0.0, float(decision['output_limit']))
                if speed > 1e-9 and limit < speed:
                    k = limit / speed
                    vx, vy = vx * k, vy * k
                out.linear.x = vx
                out.linear.y = vy
                out.angular.z = float(self.cmd.angular.z)
            self.pub.publish(out)
            if now - self.last_log >= self.log_period:
                self.last_log = now
                payload = {
                    'selected_level': decision['selected_level'],
                    'target_speed': decision['target_speed'],
                    'output_limit': decision['output_limit'],
                    'policy_target': policy_target,
                    'policy_source': policy_source,
                    'reason': decision['reason'],
                    'valid': feature.valid,
                    'clearance': feature.clearance,
                    'obstacle_distance': feature.obstacle_distance,
                    'obstacle_lateral': feature.obstacle_lateral,
                    'curvature': feature.curvature,
                    'goal_distance': feature.goal_distance,
                    'speed': feature.speed,
                    'recovery': feature.recovery,
                    'policy_key': policy_key,
                    'cmd_speed': math.hypot(out.linear.x, out.linear.y),
                }
                self.get_logger().info(json.dumps(payload))

    rclpy.init()
    node = ContextSpeedLimiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    start_ros_node()
