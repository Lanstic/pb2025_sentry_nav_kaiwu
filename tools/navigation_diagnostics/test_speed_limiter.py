import math
import sys
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))

from context_speed_limiter import (  # noqa: E402
    SpeedFeatures, SpeedLimiterCore, SpeedPolicy, clearance_at, corridor_obstacle_from_points,
    lateral_obstacle_from_points, nearest_corridor_obstacle, path_curvature,
    path_corridor_obstacle, pointcloud_xy_intensity, policy_state_key,
    q_softmax_target, quantize_level, terrain_obstacle_points,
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


def test_path_corridor_obstacle_follows_detour_path():
    robot = (0.0, 0.0)
    straight = [(0.0, 0.0), (-1.0, 0.0), (-2.0, 0.0), (-3.0, 0.0)]
    obstacle_on_path = [(-1.5, 0.2)]
    d = path_corridor_obstacle(obstacle_on_path, robot, straight, 0.6, 3.0)
    assert abs(d - math.hypot(1.5, 0.2)) < 1e-9
    detour = [(0.0, 0.0), (-0.5, 0.0), (-1.0, -0.8),
              (-2.0, -1.0), (-3.0, -0.5)]
    obstacle_beside_detour = [(-1.5, -0.2)]
    assert path_corridor_obstacle(
        obstacle_beside_detour, robot, detour, 0.6, 3.0) == float('inf')
    behind = [(0.5, 0.0)]
    assert path_corridor_obstacle(behind, robot, straight, 0.6, 3.0) == float('inf')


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


def test_zero_policy_action_keeps_open_rule_envelope():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.3, 0.5, 0.8, 1.2, 1.6, 2.0),
                            open_clearance=1.2, narrow_clearance=0.45,
                            narrow_min_speed=0.15, obstacle_stop=1.1,
                            upshift_hold_s=0.15)
    open_state = SpeedFeatures(clearance=0.7, obstacle_distance=float('inf'),
                               curvature=0.35, valid=True, goal_distance=2.3,
                               speed=0.0, obstacle_lateral=float('inf'))
    r = core.step(0.02, open_state, policy_level=0.0)
    assert r['selected_level'] > 0.0
    assert r['reason'] == 'policy_zero_fallback'
    blocked = SpeedFeatures(clearance=0.7, obstacle_distance=0.5,
                            curvature=0.0, valid=True, goal_distance=2.3,
                            speed=0.0, obstacle_lateral=0.3)
    r = core.step(0.04, blocked, policy_level=0.0)
    assert r['output_limit'] == 0.0


def test_recovery_escape_is_not_zeroed_by_forward_obstacle():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.3, 0.5, 0.8, 1.2, 1.6, 2.0),
                            obstacle_stop=0.9, recovery_level=0.5,
                            accel_rate=4.0, decel_rate=4.0, upshift_hold_s=0.0)
    trapped = SpeedFeatures(clearance=2.0, obstacle_distance=0.5,
                            curvature=0.0, recovery=True, valid=True,
                            goal_distance=3.0, speed=0.0)
    r = core.step(0.02, trapped)
    assert r['selected_level'] == 0.5
    assert r['caps']['obstacle'] == float('inf')
    r = core.step(0.04, trapped)
    assert r['output_limit'] > 0.0
    normal = SpeedFeatures(clearance=2.0, obstacle_distance=0.5,
                           curvature=0.0, recovery=False, valid=True,
                           goal_distance=3.0, speed=0.0)
    r = core.step(0.06, normal)
    assert r['output_limit'] == 0.0


def test_terrain_obstacle_points_ignore_ground_residuals():
    x = np.array([0.5, 1.0, 1.5, 2.0, 3.0])
    y = np.array([0.0, 0.2, 0.4, 0.6, 0.8])
    z = np.zeros(5)
    intensity = np.array([0.0, 0.09, 0.15, 2.1, np.nan])
    kept = terrain_obstacle_points(x, y, z, intensity,
                                   min_height=0.10, max_height=2.0)
    assert kept.tolist() == [[1.5, 0.4]]
    bad = terrain_obstacle_points(np.array([0.0]), np.array([0.0]),
                                  np.array([0.0]), np.array([np.inf]))
    assert bad.shape == (0, 2)


def test_pointcloud_xy_intensity_decodes_float32_fields():
    from types import SimpleNamespace

    fields = [SimpleNamespace(name=name, offset=4 * index, datatype=7)
              for index, name in enumerate(('x', 'y', 'z', 'intensity'))]
    values = np.array([[1.5, 0.5, 0.2, 0.05],
                       [2.5, -0.4, 0.3, 0.20]], dtype='<f4')
    msg = SimpleNamespace(fields=fields, point_step=16, width=2, height=1,
                          data=values.tobytes())
    x, y, z, intensity = pointcloud_xy_intensity(msg)
    assert np.allclose(x, values[:, 0])
    assert np.allclose(y, values[:, 1])
    assert np.allclose(z, values[:, 2])
    assert np.allclose(intensity, values[:, 3])
    msg.point_step = 12
    assert pointcloud_xy_intensity(msg) is None


def test_curvature_detects_turn():
    straight = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    assert path_curvature(straight) == 0.0
    turn = [(0.0, 0.0), (0.5, 0.0), (0.854, 0.354)]
    assert path_curvature(turn, distance_ahead=1.2) > 1.0


def test_relaxed_clearance_does_not_over_slow_outside_inflation_band():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50),
                            open_clearance=0.6, narrow_clearance=0.42,
                            narrow_min_speed=0.30, upshift_hold_s=0.0)
    near = SpeedFeatures(clearance=0.50, obstacle_distance=float('inf'),
                         curvature=0.0, recovery=False, valid=True)
    assert core.step(0.02, near)['selected_level'] == 0.30
    clear = SpeedFeatures(clearance=0.70, obstacle_distance=float('inf'),
                          curvature=0.0, recovery=False, valid=True)
    assert core.step(0.04, clear)['selected_level'] == 0.50


def test_narrow_obstacle_corridor_ignores_safe_side_obstacle():
    robot = (0.0, 0.0)
    straight = [(0.0, 0.0), (-1.0, 0.0), (-2.0, 0.0), (-3.0, 0.0)]
    assert path_corridor_obstacle([(-1.5, 0.45)], robot, straight, 0.30, 3.0) == float('inf')
    d = path_corridor_obstacle([(-1.5, 0.20)], robot, straight, 0.30, 3.0)
    assert abs(d - math.hypot(1.5, 0.20)) < 1e-9


def test_q_softmax_target_is_continuous_and_temperature_sensitive():
    levels = (0.0, 0.15, 0.30, 0.50, 0.80, 1.20)
    uniform = q_softmax_target([0.0] * 6, levels, 0.1)
    assert abs(uniform - sum(levels) / 6.0) < 1e-9
    q = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    cold = q_softmax_target(q, levels, 0.01)
    hot = q_softmax_target(q, levels, 1.0)
    assert 1.15 < cold <= 1.20
    assert uniform < hot < cold <= 1.2


def test_continuous_core_ramps_to_soft_target_with_safety_ceiling():
    levels = (0.0, 0.15, 0.30, 0.50, 0.80, 1.20)
    core = SpeedLimiterCore(levels=levels, open_clearance=0.6,
                            narrow_clearance=0.42, narrow_min_speed=0.30,
                            obstacle_stop=0.9, obstacle_decel=3.0,
                            accel_rate=4.0, decel_rate=4.0, continuous=True)
    open_feature = SpeedFeatures(clearance=3.0, obstacle_distance=float('inf'),
                                 curvature=0.0, recovery=False, valid=True)
    r = core.step(0.0, open_feature, policy_target=0.73)
    assert r['target_speed'] == 0.73
    assert r['selected_level'] == 0.50
    r = core.step(0.05, open_feature, policy_target=0.73)
    assert abs(r['output_limit'] - 0.20) < 1e-9
    for i in range(2, 12):
        r = core.step(0.05 * i, open_feature, policy_target=0.73)
    assert abs(r['output_limit'] - 0.73) < 1e-9
    capped_feature = SpeedFeatures(clearance=0.50, obstacle_distance=float('inf'),
                                   curvature=0.0, recovery=False, valid=True)
    r = core.step(1.0, capped_feature, policy_target=1.2)
    assert r['target_speed'] < 1.2
    assert r['caps']['clearance'] == r['target_speed']


def test_continuous_jerk_limit_smooths_acceleration():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20),
                            open_clearance=0.6, narrow_clearance=0.42,
                            narrow_min_speed=0.30, accel_rate=4.0,
                            decel_rate=4.0, jerk_limit=2.0, continuous=True,
                            upshift_hold_s=0.0)
    feature = SpeedFeatures(clearance=3.0, obstacle_distance=float('inf'),
                            curvature=0.0, recovery=False, valid=True)
    speeds = []
    accels = []
    prev = 0.0
    # A rest-to-rest 1.2 m/s step at 2 m/s³ needs at least 1.55 s.
    for i in range(36):
        r = core.step(0.05 * i, feature, policy_target=1.2)
        speeds.append(r['output_limit'])
        accels.append((r['output_limit'] - prev) / 0.05 if i else 0.0)
        prev = r['output_limit']
    assert speeds[-1] == 1.2
    assert max(accels) <= 4.0 + 1e-9
    rate_changes = [abs(accels[i] - accels[i - 1])
                    for i in range(1, len(accels))]
    assert max(rate_changes) <= 2.0 * 0.05 + 1e-9


def test_q_table_dispatch_respects_discrete_switch_and_action_order():
    levels = (0., .5, 1.2)
    key = '7-7-0-6-0-6'
    payload = {'levels': levels, 'policy': {key: .5},
               'q_values': {key: [0., .1, 0.]}}
    discrete = SpeedPolicy(payload, levels, False, .05)
    assert discrete.lookup(key) == (.5, None, 'discrete')
    assert discrete.lookup('7-7-0-6-2-6') == (None, None, 'missing')
    continuous = SpeedPolicy(payload, levels, True, .05)
    level, target, source = continuous.lookup(key)
    assert level is None and source == 'exact'
    assert math.isclose(target, (.5 * math.exp(2.) + 1.2) / (math.exp(2.) + 2.))
    with np.testing.assert_raises(ValueError):
        SpeedPolicy(payload, (0., .8, 1.2), True, .05)
    with np.testing.assert_raises(ValueError):
        SpeedPolicy(dict(payload, bins={'speed': [.4]}), levels, True, .05)


def test_unseen_state_uses_nearest_q_rows_without_rule_quantization():
    levels = (0., 1.2)
    policy = SpeedPolicy({'levels': levels, 'q_values': {
        '7-7-0-6-0-6': [0., 1.], '7-7-0-6-2-6': [1., 0.],
        '0-0-0-0-0-0': [1., 0.]}}, levels, True, .05)
    level, target, source = policy.lookup('7-7-0-6-1-6')
    assert level is None and source == 'nearest'
    assert math.isclose(target, .6)
    for table in ({}, {'7-7-0-6-0-6': [float('nan'), 0.]}):
        with np.testing.assert_raises(ValueError):
            SpeedPolicy({'q_values': table}, levels, True, .05)


def test_continuous_hard_caps_and_restart_after_invalid_input():
    for constrained in (SpeedFeatures(clearance=.4), SpeedFeatures(curvature=16.),
                        SpeedFeatures(obstacle_distance=.3)):
        core = SpeedLimiterCore(levels=(0., .5, 1.2), continuous=True, jerk_limit=8.,
                                accel_rate=4., decel_rate=4.)
        for j in range(24):
            core.step(j * .05, SpeedFeatures(), policy_target=1.2)
        out = core.step(1.2, constrained, policy_target=1.2)
        assert out['output_limit'] <= min(out['caps'].values())
        if constrained.obstacle_distance < .75:
            assert out['output_limit'] == 0.
        core.step(1.25, SpeedFeatures(valid=False))
        resumed = core.step(1.3, SpeedFeatures(), policy_target=1.2)
        assert 0. < resumed['output_limit'] <= 8. * .05 ** 2 + 1e-9


def test_jerk_bound_includes_settling_and_restarting():
    core = SpeedLimiterCore(levels=(0., .5, 1.2), continuous=True, jerk_limit=8.,
                            accel_rate=4., decel_rate=4.)
    targets = np.repeat([.83, .32, 1.1], 45)
    speeds = [core.step(i * .05, SpeedFeatures(), policy_target=v)['output_limit']
              for i, v in enumerate(targets)]
    np.testing.assert_allclose(speeds[44::45], targets[44::45], atol=1e-8)
    assert max(abs(np.diff(speeds, n=2))) <= 8. * .05 ** 2 + 1e-9


def test_sparse_q_inference_does_not_copy_a_single_distant_stop():
    policy = SpeedPolicy({'q_values': {'7-7-0-6-0-1': [1., 0.],
                                       '7-7-0-6-1-1': [0., 1.],
                                       '7-7-0-6-0-2': [0., 1.]}},
                         (0., .5), True, .05)
    assert policy.lookup('7-7-0-6-0-1')[1] < 1e-6
    # The nearest state is five bins away, the other two six each.
    expected = .5 * (2 / 6) / (1 / 5 + 2 / 6)
    assert math.isclose(policy.lookup('7-7-5-6-0-1')[1], expected, abs_tol=1e-8)


def test_lateral_warning_envelope_slows_for_crossing_obstacle():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20),
                            open_clearance=0.6, narrow_clearance=0.42,
                            narrow_min_speed=0.30, obstacle_stop=0.9,
                            obstacle_decel=3.0, lateral_warn_range=0.8,
                            lateral_stop_clear=0.35, continuous=True)
    far = SpeedFeatures(clearance=3.0, obstacle_distance=float('inf'),
                        curvature=0.0, recovery=False, valid=True,
                        obstacle_lateral=0.90)
    near = SpeedFeatures(clearance=3.0, obstacle_distance=float('inf'),
                         curvature=0.0, recovery=False, valid=True,
                         obstacle_lateral=0.60)
    stop = SpeedFeatures(clearance=3.0, obstacle_distance=float('inf'),
                         curvature=0.0, recovery=False, valid=True,
                         obstacle_lateral=0.30)
    r_far = core.step(0.0, far, policy_target=1.2)
    r_near = core.step(0.05, near, policy_target=1.2)
    r_stop = core.step(0.10, stop, policy_target=1.2)
    assert r_far['caps']['lateral'] == 1.20
    assert 0.0 < r_near['caps']['lateral'] < 1.20
    assert r_stop['caps']['lateral'] == 0.0
    assert r_stop['target_speed'] == 0.0


def test_continuous_recovery_ignores_policy_and_proximity_caps():
    core = SpeedLimiterCore(levels=(0., .5, .8, 1.2), continuous=True,
                            jerk_limit=8., accel_rate=4., decel_rate=4.,
                            recovery_level=.8, obstacle_stop=.5,
                            lateral_warn_range=.8, lateral_stop_clear=.35)
    # Start from rest with policy asking zero and a close lateral/path obstacle.
    rec = SpeedFeatures(recovery=True, obstacle_distance=.2, obstacle_lateral=.2,
                        clearance=.4, curvature=8.0, valid=True)
    out = None
    for i in range(20):
        out = core.step(i * .05, rec, policy_target=0.0)
    assert out['reason'] == 'recovery'
    assert out['target_speed'] == .8
    assert abs(out['output_limit'] - .8) < 1e-9
    # Without recovery the same geometry still stops.
    normal = SpeedFeatures(valid=True, obstacle_distance=.2)
    stopped = core.step(1.05, normal, policy_target=1.2)
    assert stopped['output_limit'] == 0.0
