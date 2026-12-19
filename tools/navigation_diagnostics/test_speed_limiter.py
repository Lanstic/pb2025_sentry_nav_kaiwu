import math
import sys
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))

from context_speed_limiter import (  # noqa: E402
    SpeedFeatures, SpeedLimiterCore, clearance_at, corridor_obstacle_from_points,
    lateral_obstacle_from_points, nearest_corridor_obstacle, path_curvature,
    policy_state_key, quantize_level,
)


def test_quantize_and_open_cap():
    levels = (0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00)
    assert quantize_level(1.99, levels) == 1.60
    core = SpeedLimiterCore(levels=levels, open_clearance=1.5, narrow_clearance=0.6)
    r = core.step(0.02, SpeedFeatures(clearance=3.0, obstacle_distance=99.0,
                                      curvature=0.0, recovery=False, valid=True))
    assert r['selected_level'] == 2.0


def test_narrow_corridor_slows_and_upshift_holds():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00),
                            open_clearance=1.5, narrow_clearance=0.6,
                            upshift_hold_s=0.5)
    narrow = SpeedFeatures(clearance=0.55, obstacle_distance=99.0,
                           curvature=0.0, recovery=False, valid=True)
    r = core.step(0.02, narrow)
    assert r['selected_level'] <= 0.15
    for _ in range(5):
        core.step(0.02, narrow)
    open_ = SpeedFeatures(clearance=2.5, obstacle_distance=99.0,
                          curvature=0.0, recovery=False, valid=True)
    r = core.step(0.02, open_)
    assert r['selected_level'] <= 0.15


def test_obstacle_braking_envelope_is_continuous():
    core = SpeedLimiterCore(obstacle_stop=0.75, obstacle_decel=2.0, upshift_hold_s=0.0)
    near = core.step(0.02, SpeedFeatures(obstacle_distance=0.76))
    assert near['caps']['obstacle'] < 0.25
    far = core.step(0.04, SpeedFeatures(obstacle_distance=2.0))
    assert abs(far['caps']['obstacle'] - math.sqrt(2 * 2.0 * 1.25)) < 1e-9


def test_obstacle_stops_and_curvature_caps_speed():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00),
                            obstacle_stop=0.55, obstacle_decel=1.5, obstacle_margin=0.35)
    stop = SpeedFeatures(clearance=3.0, obstacle_distance=0.50, curvature=0.0,
                         recovery=False, valid=True)
    assert core.step(0.02, stop)['output_limit'] == 0.0
    curve = SpeedFeatures(clearance=3.0, obstacle_distance=99.0, curvature=2.0,
                          recovery=False, valid=True)
    r = core.step(0.02, curve)
    assert r['selected_level'] <= 0.80


def test_invalid_or_recovery_fallback_and_smoothing():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00),
                            recovery_level=0.15, accel_rate=1.0, decel_rate=2.0,
                            upshift_hold_s=0.2)
    bad = SpeedFeatures(valid=False)
    assert core.step(0.02, bad)['output_limit'] == 0.0
    rec = SpeedFeatures(recovery=True, valid=True)
    r = core.step(0.02, rec)
    assert r['selected_level'] <= 0.15
    ok = SpeedFeatures(clearance=3.0, obstacle_distance=99.0, curvature=0.0,
                       recovery=False, valid=True)
    prev = None
    for k in range(60):
        r = core.step(0.02 + 0.02 * k, ok)
        if prev is not None:
            assert r['output_limit'] >= prev - 1e-9
        prev = r['output_limit']
    assert r['output_limit'] > 0.5
    assert r['output_limit'] <= 2.0


def test_clearance_distance_transform_and_scan_corridor():
    occupancy = np.zeros((50, 50), dtype=np.int8)
    occupancy[0, :] = 100
    occupancy[10, 0:20] = -1
    d = clearance_at(occupancy, 0.05, origin=(-1.25, -1.25), x=0.0, y=0.0)
    assert abs(d - 1.25) < 0.08
    occupancy[25, 0:20] = 100
    d_wall = clearance_at(occupancy, 0.05, origin=(-1.25, -1.25), x=0.0, y=0.0)
    assert 0.2 < d_wall < 0.8
    angles = [-math.pi / 2, 0.0, math.pi / 2]
    ranges = [9.0, 0.9, 0.3]
    result = nearest_corridor_obstacle(angles, ranges, 0.0,
                                       corridor_half_width=0.55)
    assert abs(result - 0.9) < 1e-9


def test_map_corridor_points_uses_path_tangent_and_lateral_width():
    points = [(1.0, 0.1), (0.8, 1.0), (-0.5, 0.0), (2.0, 0.4)]
    robot = (0.0, 0.0)
    # Path tangent points west (-X): (2.0, 0.4) is behind, (1.0, 0.1)
    # is not in corridor when heading east/west is swapped appropriately.
    east = corridor_obstacle_from_points(points, robot, (1.0, 0.0), 0.6)
    assert abs(east - math.hypot(1.0, 0.1)) < 1e-9
    west = corridor_obstacle_from_points(points, robot, (-1.0, 0.0), 0.6)
    assert abs(west - 0.5) < 1e-9
    wide = corridor_obstacle_from_points(points, robot, (1.0, 0.0), 1.1)
    assert abs(wide - math.hypot(1.0, 0.1)) < 1e-9
    side = corridor_obstacle_from_points([(0.8, 1.0)], robot, (1.0, 0.0), 1.1)
    assert abs(side - math.hypot(0.8, 1.0)) < 1e-9


def test_lateral_obstacle_feature_uses_forward_window():
    points = [(1.0, 5.0), (0.5, 0.3), (4.0, 0.0), (-1.0, 0.1)]
    lateral = lateral_obstacle_from_points(points, (0.0, 0.0), (1.0, 0.0), 3.0)
    assert abs(lateral - 0.3) < 1e-9


def test_policy_state_and_override_level():
    feature = SpeedFeatures(clearance=2.0, obstacle_distance=float('inf'),
                            curvature=0.2, valid=True, goal_distance=99.0,
                            speed=0.0, obstacle_lateral=99.0)
    assert policy_state_key(feature) == '5-7-0-6-0-6'
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.3, 0.5, 0.8, 1.2, 1.6, 2.0),
                            upshift_hold_s=0.0)
    result = core.step(0.02, feature, policy_level=1.2)
    assert result['selected_level'] == 1.2
    assert result['reason'] == 'policy'


def test_curvature_detects_turn():
    straight = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    assert path_curvature(straight) == 0.0
    turn = [(0.0, 0.0), (0.5, 0.0), (0.854, 0.354)]
    assert path_curvature(turn, distance_ahead=1.2) > 1.0
