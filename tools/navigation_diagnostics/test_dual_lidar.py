import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import near_obstacle_detector as near_det
import t100_cloud_adapter as adapter


def test_t100_adapter_transform_and_voxel():
    x = np.array([1., 0., 0., 0.01])
    y = np.array([0., 1., 0., 0.01])
    z = np.array([0., 0., 1., 0.01])
    inten = np.arange(4, dtype=float)
    rot = SimpleNamespace(x=0., y=0., z=np.sin(np.pi / 4), w=np.cos(np.pi / 4))
    cx, cy, cz, ci = adapter.transform_cloud(
        x, y, z, inten, (1., 2., 3.), rot)
    # 90 deg yaw maps +X -> +Y
    np.testing.assert_allclose(cx[:3], [1., 0., 1.], atol=1e-6)
    np.testing.assert_allclose(cy[:3], [3., 2., 2.], atol=1e-6)
    np.testing.assert_allclose(cz[:3], [3., 3., 4.], atol=1e-6)
    np.testing.assert_allclose(ci, inten)
    vx, vy, vz, vi = adapter.voxel_downsample(
        np.array([0.01, 0.02, 1.0]), np.array([0.01, 0.02, 1.0]),
        np.array([0.01, 0.02, 1.0]), np.array([1., 2., 3.]), 0.08)
    assert len(vx) == 2


def test_near_detector_filter_and_merge():
    x = np.array([1.0, 0.2, 1.0, 1.0, 4.0], dtype=float)
    y = np.array([0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    z = np.array([0.5, 0.5, 0.05, 1.9, 0.5], dtype=float)
    px, py, pz, ph = near_det.filter_points(
        x, y, z, (0., 0., 0.), self_radius=.5, max_range=3.0,
        min_height=.13, max_height=1.5, voxel_size=.08)
    assert len(px) == 1
    assert abs(float(ph[0]) - .5) < 1e-6

    from std_msgs.msg import Header
    published = []
    det = near_det.NearObstacleDetector.__new__(near_det.NearObstacleDetector)
    det.sources = {
        'mid': (time.monotonic(), np.array([[1., 0., .5, .5]], dtype='<f4')),
        'extra': (time.monotonic(), np.array([[2., 0., .4, .4]], dtype='<f4')),
    }
    det.source_timeout = .5
    det.voxel_size = .08
    det.pub = SimpleNamespace(publish=published.append)
    header = Header(frame_id='odom')
    det._publish_merged(SimpleNamespace(header=header))
    assert len(published) == 1
    assert published[0].width == 2
    # Expired source is dropped.
    det.sources['mid'] = (time.monotonic() - 2.0,
                          np.array([[9., 0., .5, .5]], dtype='<f4'))
    published.clear()
    det._publish_merged(SimpleNamespace(header=Header(frame_id='odom')))
    assert published[0].width == 1
