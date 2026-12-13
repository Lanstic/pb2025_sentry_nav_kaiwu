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
    import rclpy
    from types import SimpleNamespace

    destroyed = []
    monkeypatch.setattr(module, 'SelfFilter',
                        lambda: SimpleNamespace(destroy_node=lambda: destroyed.append(True)))

    def already_stopped(node):
        rclpy.shutdown()
        raise exc

    monkeypatch.setattr(rclpy, 'spin', already_stopped)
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
