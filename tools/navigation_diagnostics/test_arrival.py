"""Regression checks for the relay and goal acceptance."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from chassis_drive import limit_xy


def test_diagonal():
    x, y = limit_xy(.3, -.3, .3, .70)
    assert math.hypot(x, y) == pytest.approx(.21)
    assert x == -y
    assert limit_xy(0., .1, .3, 1.) == (0., .1)


@pytest.mark.parametrize('bad', [-1., 0., math.nan, math.inf])
def test_invalid(bad):
    assert limit_xy(.3, .2, bad, .70) == (0., 0.)
    assert limit_xy(.3, .2, .30, bad) == (0., 0.)
    assert limit_xy(.3, .2, .30, 1.1) == (0., 0.)
    assert limit_xy(.3, math.nan, .3, 1.) == (0., 0.)


def test_no_stale_or_failed_success():
    from accept_test import Arrival
    a = Arrival()
    for i in range(200):
        assert not a.update(i/50, 6, .02, 0., 0., True)
    for i in range(200, 300):
        assert not a.update(i/50, 4, .02, 0., 0., False)
    for i in range(300, 350):
        assert not a.update(i/50, 4, .02, 0., 0., True)
    assert not a.update(7., 4, .02, .03, 0., True)
    assert not a.update(7.1, 4, .02, 0., 0., True)
    assert not a.update(8.3, 4, .02, 0., 0., True)
    assert not a.update(8.4, 4, .02, 0., .01, True)
    assert not a.update(8.5, 4, .08, 0., 0., True)
    for i in range(430, 490):
        accepted = a.update(i/50, 4, .02, 0., 0., True)
    assert accepted


def test_model_if_present(tmp_path):
    import numpy as np
    from urdf_sim.model import ARCHIVE, adapt, geometry

    if not ARCHIVE.exists():
        pytest.skip('27sentry CAD archive is local and not redistributed')
    model = tmp_path/'test.urdf'
    adapt(ARCHIVE, model)
    projection, radii = geometry(model)
    np.testing.assert_allclose(radii, .039652, atol=.00001)
    np.testing.assert_allclose(abs(projection[:, 2]), .23, atol=.00001)
    response = np.linalg.pinv(projection) @ np.sign(projection[:, :2])
    assert np.linalg.norm(response[:2], ord=2) == pytest.approx(math.sqrt(2), abs=.001)
    assert np.linalg.norm(response[:2], ord=2) * .70 < 1.


@pytest.mark.parametrize('hold,yaw_at_command,yaw,expected', [
    (False, .3, math.pi/2, (.14, 0.)),
    (True, .3, .3, (.14, 0.)),
    (True, 0., math.pi/2, (0., -.14)),
    (True, None, math.pi/2, (.14, 0.)),
])
def test_body_velocity_conversion(hold, yaw_at_command, yaw, expected):
    from types import SimpleNamespace
    from chassis_drive import ChassisDrive, Twist
    from rclpy.time import Time

    values = dict(world_hold=hold, input_timeout=.3, max_total_wz=1.5, mode='none',
                  max_linear_speed=.3, linear_command_scale=.7)
    sent = []
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: Time()),
                           get_parameter=lambda k: SimpleNamespace(value=values[k]),
                           yaw_now=yaw_at_command, pub=SimpleNamespace(publish=sent.append))
    msg = Twist()
    msg.linear.x = .2
    ChassisDrive.on_cmd(node, msg)
    node.yaw_now = yaw
    ChassisDrive.tick(node)
    assert (sent[0].linear.x, sent[0].linear.y) == pytest.approx(expected)
