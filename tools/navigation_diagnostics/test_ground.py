"""Flat-floor projection only. No changes to the registered localization cloud."""
from pathlib import Path
import sys

import numpy as np
import pytest
from rclpy.executors import ExternalShutdownException

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pointcloud_self_filter import ground_mask


def floor():
    x, y = np.meshgrid(np.linspace(-1., 1., 17), np.linspace(.52, 1.4, 10))
    x, y = x.ravel(), y.ravel()
    z = .006 * x - .004 * y + .004 + .003 * np.sin(12*x)
    return np.vstack((x, y, z))


def test_keep_small_obstacles_on_slight_slope():
    points = floor()
    items = points[:, ::5].copy()
    items[2] += .020
    mask = ground_mask(*np.hstack([points, items]))
    assert mask[:points.shape[1]].all()
    assert not mask[points.shape[1]:].any()


def test_no_support_or_raised_platform_does_not_clear():
    points = floor()
    assert not ground_mask(*points[:, :8]).any()
    assert not ground_mask(*points[:, :17]).any()
    points[2] += .02
    assert not ground_mask(*points).any()


def test_keep_drop_wall_step_and_disconnected_returns():
    extra = np.array([[0., 0., .5, 2.2, -.5], [.8, .8, .8, 0., -.8],
                      [-.04, .03, .8, .002, .002]])
    assert not ground_mask(*np.hstack([floor(), extra]))[-5:].any()


def test_nearby_vertical_edge_overrides_floor_fit():
    # Both returns are inside the residual band, but the upper one belongs to
    # a low step rather than the same surface.
    points = floor()
    pair = np.array([[.10, .11], [.75, .75], [-.007, .013]])
    mask = ground_mask(*np.hstack([points, pair]))
    assert not mask[-1]


@pytest.mark.parametrize("exc", [KeyboardInterrupt, ExternalShutdownException])
def test_shutdown_after_signal_is_idempotent(monkeypatch, exc):
    import pointcloud_self_filter as module
    import nav_sensor_spin
    from types import SimpleNamespace

    destroyed = []
    monkeypatch.setattr(module, 'SelfFilter',
                        lambda: SimpleNamespace(destroy_node=lambda: destroyed.append(True)))
    monkeypatch.setattr(nav_sensor_spin.rclpy, 'init', lambda *a, **k: None)
    monkeypatch.setattr(nav_sensor_spin.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(nav_sensor_spin.rclpy, 'try_shutdown', lambda: None)
    monkeypatch.setattr(nav_sensor_spin.signal, 'signal', lambda *a: None)

    def already_stopped(node, timeout_sec=0.1):
        raise exc

    monkeypatch.setattr(nav_sensor_spin.rclpy, 'spin_once', already_stopped)
    module.main()
    assert destroyed == [True]


@pytest.mark.parametrize("n", [3, 5])
def test_compact_low_object_with_occluded_floor(n):
    # A low flat top may bias a fitted plane even when the support is broad.
    x, y, z = floor()
    outside = (np.abs(x) > .06) | (np.abs(y-.8) > .06)
    bx, by = np.meshgrid(np.linspace(-.04, .04, n), np.linspace(.76, .84, n))
    top = np.vstack([bx.ravel(), by.ravel(), np.full(n*n, .012)])
    mask = ground_mask(*np.hstack([np.vstack((x, y, z))[:, outside], top]))
    assert not mask[-n*n:].any()


def test_supported_radial_floor_bias():
    # Nearby returns show a small radius-dependent bias across multiple azimuths.
    r, a = np.meshgrid(np.linspace(.55, 1.95, 11), np.linspace(.3, 2.8, 7))
    r, a = r.ravel(), a.ravel()
    z = .014 * np.maximum(0., (1.15-r)/.6)
    z[11] += .009
    mask = ground_mask(r*np.cos(a), r*np.sin(a), z)
    assert mask[11]


def test_initial_scan_waits_for_center_transform():
    from pointcloud_self_filter import SelfFilter
    from types import SimpleNamespace as Obj
    published = []
    node = Obj(robot_center=lambda *_: None, pub=Obj(publish=published.append),
               get_logger=lambda: Obj(warning=lambda *args, **kwargs: None))
    msg = Obj(header=Obj(stamp=0, frame_id='odom'), width=1, height=1, point_step=12,
              fields=[Obj(name=k, offset=i*4) for i, k in enumerate('xyz')],
              data=bytes(12))
    SelfFilter.on_cloud(node, msg)
    assert not published


def projection_fixture():
    from types import SimpleNamespace as Obj
    from sensor_msgs.msg import PointCloud2, PointField
    from pointcloud_self_filter import SelfFilter

    published = []
    node = Obj(robot_center=lambda *_: (0., 0., 0.), pub=Obj(publish=published.append),
               get_logger=lambda: Obj(warning=lambda *args, **kwargs: None),
               get_parameter=lambda _: Obj(value=True), radius=.5, z_min=0., z_max=1.,
               stats=[0, 0], startup_wait=0)

    def feed(points):
        msg = PointCloud2(height=1, width=points.shape[1], point_step=12,
                          row_step=12*points.shape[1])
        msg.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate('xyz')]
        msg.data = points.T.astype('<f4').tobytes()
        SelfFilter.on_cloud(node, msg)

    return feed, published


def test_first_rejected_fit_is_not_a_slam_seed():
    # A 28 mm intercept exceeds the 22 mm gate despite plausible local heights.
    x, y, z = floor()
    rejected = np.vstack([x, y, .028-.020*y])
    assert not ground_mask(*rejected).any()
    feed, published = projection_fixture()
    feed(rejected)
    assert not published
    wall = np.array([[-.75], [0.], [.8]])
    feed(np.hstack([floor(), wall]))
    assert len(published) == 1 and published[0].width == 1
    feed(rejected)
    assert len(published) == 2 and published[1].width == len(x)


def test_unsupported_scene_is_not_silently_erased():
    feed, published = projection_fixture()
    points = floor()
    points[2] = .020
    for _ in range(6):
        feed(points)
    assert published and all(m.width == points.shape[1] for m in published)
    feed, published = projection_fixture()
    feed(np.array([[-.75], [0.], [.8]]))
    assert len(published) == 1 and published[0].width == 1


def test_corridor_floor_beyond_two_metres_preserves_walls_and_low_tops():
    x, y = np.meshgrid(np.arange(-.65, .66, .13), np.arange(1.8, 3.01, .12))
    z = -.002*y + .003*np.sin(4*x)
    corridor = np.vstack([x.ravel(), y.ravel(), z.ravel()])
    far = corridor[1] > 2.10
    assert ground_mask(*corridor)[far].all()
    bx, by = np.meshgrid([-.04, 0., .04], [2.45, 2.49, 2.53])
    top = np.vstack([bx.ravel(), by.ravel(), np.full(9, .005)])
    wall = np.array([[.75], [2.4], [.5]])
    outside = (abs(corridor[0]) > .06) | (abs(corridor[1]-2.49) > .06)
    scene = np.hstack([corridor[:, outside], top, wall])
    assert not ground_mask(*scene)[-10:].any()


def test_far_fit_does_not_change_near_decisions():
    near = floor()
    near[1] *= .9
    far = near.copy()
    far[1] += 1.65
    far[2] += .016
    expected = ground_mask(*near)
    joined = ground_mask(*np.hstack([near, far]))
    np.testing.assert_array_equal(joined[:near.shape[1]], expected)
