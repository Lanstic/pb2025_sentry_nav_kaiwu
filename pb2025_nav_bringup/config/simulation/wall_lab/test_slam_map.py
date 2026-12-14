"""Pure geometry/filter/pose tests for the real-bag SLAM experiment."""
import tempfile
from pathlib import Path

import numpy as np

from scene import GLOBAL, World, wrap
from slam_map import (
    OccupancyMap, delayed_pose, filter_points, map_metrics, map_shift,
    predict_pose, project_scan, transform_points,
)


def test_low_mask_bounds_height():
    import os
    os.environ.setdefault('WALL_BUILD', '/tmp/unused-wall-build')
    from slam_spin import low_mask
    with tempfile.TemporaryDirectory() as d:
        world = World('low_chain', Path(d)/'world.sdf')
        low = world.low_boxes[1]
        x, y = (low[0]+low[2])/2, (low[1]+low[3])/2
        pts = np.array([[x, y, .015], [x, y, .5], [x, y, 3.0]])
        self_mask = low_mask(pts, world)
        assert list(self_mask) == [True, False, False]


def test_self_filter_cylinder_and_ground_order():
    pts = np.array([
        [0., 0., .5],       # body cylinder -> removed
        [.45, 0., .2],      # cylinder edge -> removed
        [.8, 0., .1],       # low obstacle outside cylinder -> kept
        [1.2, 0., .0],      # floor -> ground removes
    ])
    def floor(x, y, z):
        return np.abs(z) < .02
    k_raw, s_raw = filter_points(pts, 'raw')
    assert k_raw.all() and s_raw['kept'] == 4
    k_cyl, s_cyl = filter_points(pts, 'cylinder')
    assert list(k_cyl) == [False, False, True, True] and s_cyl['cylinder_removed'] == 2
    k_ground, _ = filter_points(pts, 'ground', floor)
    assert list(k_ground) == [True, True, True, False]
    k_full, s_full = filter_points(pts, 'full', floor)
    assert list(k_full) == [False, False, True, False]
    assert s_full['cylinder_removed'] == 2 and s_full['ground_removed'] == 1


def test_projection_height_gate_keeps_low_obstacle():
    pts = np.array([[1., 0., -.01], [1., 0., .08], [1., 0., 1.6]])
    assert list(project_scan(pts)) == [True, True, False]
    assert list(project_scan(pts, .02, 1.5)) == [False, True, False]
    assert list(project_scan(pts, .03, 1.5)) == [False, True, False]


def test_transform_and_map_shift():
    pts = np.array([[1., 0., .2], [0., 1., .2]])
    out = transform_points(pts, (2., 3., np.pi/2))
    np.testing.assert_allclose(out[:, :2], [[2., 4.], [1., 3.]], atol=1e-9)
    assert np.allclose(map_shift(pts, (2., 3., np.pi/2), (2., 3., np.pi/2)), 0.)
    shift = map_shift(pts, (2., 3., np.pi/2 + .1), (2., 3., np.pi/2))
    assert shift.max() > .09


def test_delayed_pose_predict_recovers_constant_turn():
    hist = [(i*.05, .2*i*.05, 0., wrap(3.*i*.05)) for i in range(6)]
    raw = delayed_pose(hist, .25, .04)
    pred = predict_pose(hist, .25, .04)
    truth = np.array([.2*.25, 0., 3.*.25])
    assert abs(wrap(pred[2]-truth[2])) < abs(wrap(raw[2]-truth[2]))
    assert abs(wrap(pred[2]-truth[2])) < .02


def test_occupancy_hits_and_truth_metrics():
    with tempfile.TemporaryDirectory() as d:
        world = World('low', Path(d)/'world.sdf')
        occ = OccupancyMap(min_hits=2)
        floor_pt = np.array([[-0.5, 1.0, 0.], [-0.5, 1.0, 0.]])
        occ.mark(floor_pt)
        assert occ.occupied.sum() == 0
        occ.mark(floor_pt)
        assert occ.occupied.sum() == 1
        low = world.low_boxes[0]
        box_pt = np.array([[(low[0]+low[2])/2, (low[1]+low[3])/2, .08]])
        occ.mark(box_pt)
        occ.mark(box_pt)
        mm = map_metrics(world, world.path, occ, robot_xy=[(0., 0.)])
        assert mm['low_cells'] == 1
        assert mm['false_free_cells'] >= 1
        border = OccupancyMap()
        border.mark(np.array([[-1., -1., 0.], [1., -1., 0.], [1., 1., 0.], [-1., 1., 0.]]))
        assert abs(border.extent_margin((0., 0.)) - .6) < .05
        assert GLOBAL[0] < low[0] < GLOBAL[2]
