#!/usr/bin/env python3
"""Rule-based context speed limiter for Nav2 velocity commands.

This file first provides a ROS-independent core so the speed policy can be
unit-tested without starting ROS or Gazebo. The rclpy wrapper is added later
and imports the same core.
"""
from dataclasses import dataclass, field
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

LEVELS = (0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00)


def quantize_level(speed, levels=LEVELS):
    """Return the highest discrete level not exceeding speed."""
    if not math.isfinite(speed) or speed <= 0.0:
        return 0.0
    return max((float(v) for v in levels if v <= speed + 1e-9), default=0.0)


@dataclass
class SpeedFeatures:
    clearance: float = 99.0
    obstacle_distance: float = 99.0
    curvature: float = 0.0
    recovery: bool = False
    valid: bool = True
    speed: float = 0.0


@dataclass
class SpeedLimiterCore:
    levels: tuple = LEVELS
    open_clearance: float = 1.5
    narrow_clearance: float = 0.6
    narrow_min_speed: float = 0.15
    obstacle_stop: float = 0.55
    obstacle_margin: float = 0.35
    obstacle_decel: float = 1.5
    lat_accel: float = 1.0
    recovery_level: float = 0.15
    upshift_hold_s: float = 0.5
    accel_rate: float = 1.0
    decel_rate: float = 2.0
    target_level: float = field(init=False, default=0.0)
    output_limit: float = field(init=False, default=0.0)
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
        return math.sqrt(max(
            0.0, 2.0 * self.obstacle_decel * (distance - self.obstacle_margin)))

    def _curve_cap(self, kappa):
        if not math.isfinite(kappa) or kappa <= 1e-6:
            return float(self.levels[-1])
        return math.sqrt(self.lat_accel / kappa)

    def step(self, now, feature):
        now = float(now)
        dt = 0.0 if self._last_t is None else max(0.0, now - self._last_t)
        self._last_t = now

        if not feature.valid:
            self.output_limit = 0.0
            self.target_level = 0.0
            self._pending_level = 0.0
            self._pending_since = None
            return {
                'selected_level': 0.0,
                'target_speed': 0.0,
                'output_limit': 0.0,
                'reason': 'invalid',
                'caps': {},
            }

        caps = {
            'clearance': self._clearance_cap(float(feature.clearance)),
            'obstacle': self._obstacle_cap(float(feature.obstacle_distance)),
            'curve': self._curve_cap(float(feature.curvature)),
            'recovery': self.recovery_level if feature.recovery else float(self.levels[-1]),
        }
        cap = min(caps.values())
        level = quantize_level(cap, self.levels)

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
        reason = min(caps, key=caps.get)
        return {
            'selected_level': self.target_level,
            'target_speed': target,
            'output_limit': self.output_limit,
            'reason': reason,
            'caps': caps,
        }


def clearance_at(occupancy, resolution, origin, x, y):
    """Return free-space clearance in metres; occupied/unknown cells block."""
    blocked = np.asarray(occupancy) != 0
    dist = distance_transform_edt(~blocked) * float(resolution)
    ox, oy = float(origin[0]), float(origin[1])
    col = int(math.floor((float(x) - ox) / float(resolution)))
    row = int(math.floor((float(y) - oy) / float(resolution)))
    if not (0 <= row < dist.shape[0] and 0 <= col < dist.shape[1]):
        return 0.0
    return float(dist[row, col])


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


def path_curvature(path_xy, distance_ahead=1.2):
    """Maximum curvature magnitude in the forward window of a 2D path."""
    pts = np.asarray(path_xy, dtype=float)
    if len(pts) < 3:
        return 0.0
    steps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    keep = np.r_[True, steps > 1e-4]
    pts = pts[keep]
    if len(pts) < 3:
        return 0.0
    headings = []
    lengths = []
    for a, b in zip(pts[:-1], pts[1:]):
        seg = float(np.linalg.norm(b - a))
        lengths.append(seg)
        headings.append(math.atan2(b[1] - a[1], b[0] - a[0]))
    headings = np.unwrap(np.asarray(headings))
    total = 0.0
    kappa = 0.0
    for i in range(len(lengths)):
        total += float(lengths[i])
        if i + 1 < len(headings):
            dtheta = abs(float(headings[i + 1] - headings[i]))
            ds = max(0.5 * (lengths[i] + lengths[i + 1]), 1e-3)
            kappa = max(kappa, dtheta / ds)
        if total >= distance_ahead:
            break
    return float(kappa)
