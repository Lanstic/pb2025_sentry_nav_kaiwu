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


@pytest.mark.parametrize('rel', [0., .4, -1.2, math.pi/2])
def test_gimbal_frame_is_rotated_back_to_chassis(rel):
    from types import SimpleNamespace
    from chassis_drive import ChassisDrive, Twist
    from rclpy.time import Time

    values = dict(world_hold=False, input_timeout=.3, max_total_wz=1.5, mode='none',
                  max_linear_speed=.3, linear_command_scale=.7)
    sent = []
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: Time()),
        get_parameter=lambda k: SimpleNamespace(value=values[k]),
        yaw_now=0., joint_rel=rel, compensate_gimbal_frame=True,
        pub=SimpleNamespace(publish=sent.append))
    msg = Twist()
    msg.linear.x = .2
    ChassisDrive.on_cmd(node, msg)
    ChassisDrive.tick(node)
    # fake_vel_transform applied R(-rel); the relay must apply R(+rel).
    assert sent[0].linear.x == pytest.approx(.2 * math.cos(rel) * .7)
    assert sent[0].linear.y == pytest.approx(.2 * math.sin(rel) * .7)


def test_stationary_noise_and_distinct_samples():
    from accept_test import Arrival
    noisy, duplicate, outside = Arrival(), Arrival(), Arrival()
    for i in range(60):
        t = i*.05
        d = [.047, .083, .044, .052, .063][i % 5]
        accepted = noisy.update(t, 4, d, 0., 0., True, stamp=i)
        assert not duplicate.update(t, 4, .01, 0., 0., True, stamp=0)
        assert not outside.update(t, 4, .080, 0., 0., True, stamp=i)
    assert accepted
    assert not noisy.update(3., 4, .04, .024, 0., True, stamp=60)
    assert not noisy.update(3.05, 4, .04, 0., 0., True, stamp=61)


def test_stationary_window_resets_on_stale_jump_or_stamp_regression():
    from accept_test import Arrival
    for distance, fresh, stamp in [(.14, True, 26), (.02, False, 26), (.02, True, 2)]:
        gate = Arrival()
        for i in range(26):
            accepted = gate.update(i*.05, 4, .05, 0., 0., True, stamp=i)
        assert accepted
        assert not gate.update(1.30, 4, distance, 0., 0., fresh, stamp=stamp)
        assert not gate.update(1.35, 4, .05, 0., 0., True, stamp=27)


def test_freshness_gate_requires_recent_receive_and_stamp():
    from chassis_drive import fresh_samples

    now_ns = int(10. * 1e9)
    fresh = [(9.95, int(9.95 * 1e9)), (9.90, int(9.90 * 1e9))]
    assert fresh_samples(now_ns, 10., .125, fresh)
    assert fresh_samples(now_ns, 10., 0., [(None, None)])
    # Receive time older than the window, or header stamp older than the window.
    assert not fresh_samples(now_ns, 10., .125,
                             [(9.80, int(9.95 * 1e9)), fresh[1]])
    assert not fresh_samples(now_ns, 10., .125,
                             [fresh[0], (9.95, int(9.80 * 1e9))])
    # Reject missing samples and unreasonably future header stamps.
    assert not fresh_samples(now_ns, 10., .125, [(None, None), fresh[1]])
    assert not fresh_samples(now_ns, 10., .125,
                             [(9.95, int(10.1 * 1e9)), fresh[1]])


@pytest.mark.parametrize('stale_stream', ['odom', 'joint'])
def test_stale_samples_zero_relay_and_reset_spin(stale_stream):
    from types import SimpleNamespace as Obj
    from chassis_drive import ChassisDrive, Twist
    from rclpy.time import Time

    values = dict(mode='spin', world_hold=False, input_timeout=.3, spin_rate=3.,
                  spin_stop_delay=1., spin_when_moving_only=True, spin_move_threshold=.05,
                  spin_slew_rate=1.5, max_total_wz=3., max_linear_speed=.5,
                  linear_command_scale=.7)
    messages = []
    node = Obj(get_clock=lambda: Obj(now=lambda: Time(seconds=10.)),
               get_parameter=lambda k: Obj(value=values[k]), cmd=Twist(),
               cmd_t=Time(seconds=10.), pub=Obj(publish=messages.append),
               spin_latch=True, wz_spin=3., tick_t=0., spin_t=0.,
               bad_input_logged=False, freshness_timeout=.125, _mono=lambda: 10.,
               odom_rx_t=9.95, odom_stamp_ns=int(9.95e9),
               joint_rx_t=9.95, joint_stamp_ns=int(9.95e9),
               joint_rel=0., compensate_gimbal_frame=True, yaw_now=0.)
    if stale_stream == 'odom':
        node.odom_rx_t, node.odom_stamp_ns = 9.80, int(9.80e9)
    else:
        node.joint_rx_t, node.joint_stamp_ns = 9.80, int(9.80e9)
    node.cmd.linear.x = .2
    ChassisDrive.tick(node)
    assert messages == [Twist()]
    assert not node.spin_latch and node.wz_spin == 0. and node.wz_out == 0.
    assert node.cmd_t is None


def test_fresh_streams_pass_relay_command():
    from types import SimpleNamespace as Obj
    from chassis_drive import ChassisDrive, Twist
    from rclpy.time import Time

    values = dict(mode='none', world_hold=False, input_timeout=.3,
                  max_total_wz=1.5, max_linear_speed=.3, linear_command_scale=.7)
    messages = []
    node = Obj(get_clock=lambda: Obj(now=lambda: Time(seconds=10.)),
               get_parameter=lambda k: Obj(value=values[k]), cmd=Twist(),
               cmd_t=Time(seconds=10.), pub=Obj(publish=messages.append),
               freshness_timeout=.125, _mono=lambda: 10.,
               odom_rx_t=9.95, odom_stamp_ns=int(9.95e9),
               joint_rx_t=9.95, joint_stamp_ns=int(9.95e9),
               joint_rel=0., compensate_gimbal_frame=True, yaw_now=0.)
    node.cmd.linear.x = .2
    ChassisDrive.tick(node)
    assert messages[0].linear.x == pytest.approx(.14)


@pytest.mark.parametrize('age', [None, -.05, .31])
def test_spin_cannot_outlive_a_valid_input(age):
    from types import SimpleNamespace as Obj
    from chassis_drive import ChassisDrive, Twist
    from rclpy.time import Time

    values = dict(mode='spin', world_hold=False, input_timeout=.3, spin_rate=3.,
                  spin_stop_delay=1., spin_when_moving_only=True, spin_move_threshold=.05,
                  spin_slew_rate=1.5, max_total_wz=3., max_linear_speed=.5,
                  linear_command_scale=.7)
    messages = []
    node = Obj(get_clock=lambda: Obj(now=lambda: Time(seconds=10.)),
               get_parameter=lambda k: Obj(value=values[k]), cmd=Twist(),
               cmd_t=None if age is None else Time(seconds=10.-age),
               pub=Obj(publish=messages.append), spin_latch=True, wz_spin=3.,
               tick_t=None, spin_t=None, bad_input_logged=False)
    node.cmd.linear.y = .2
    ChassisDrive.tick(node)
    assert messages == [Twist()]
    assert not node.spin_latch and node.wz_spin == 0. and node.wz_out == 0.
