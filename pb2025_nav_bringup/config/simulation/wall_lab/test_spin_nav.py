"""Kinematics and timing regression tests. No simulation service required."""
from types import SimpleNamespace

import numpy as np
import pytest

from scene import rotate, wrap
from spin_nav import DT, TICKS, angle_error, drive, spin, transform


def test_profile():
    assert spin(0., 0., 'fixed') == 0.
    assert spin(1.1, 0., 'fixed') == pytest.approx(.625)
    assert spin(2., .30, 'fixed') == 5.
    assert spin(2., .30, 'curve') == pytest.approx(4.+.94**.4)
    assert spin(2., 0., 'curve') == 5.
    assert spin(2., 5., 'curve') == 4.
    assert spin(2., .30, 'off') == 0.
    assert spin(2., .30, 'fixed', 3.) == 3.
    assert spin(2., .30, 'curve', 3.) == pytest.approx(3*(.8+.2*.94**.4))
    assert spin(2., .30, 'off', 3.) == 0.


@pytest.mark.parametrize('wz', [-5., 0., 5.])
@pytest.mark.parametrize('age', [0., .040, .125])
def test_wrapping_and_mean_heading(wz, age):
    v = np.array([-.17, .19])
    yaw = np.pi-.01
    for q in (0., np.pi/2, -np.pi/2, 20*np.pi+.1):
        body = transform(v, yaw, q, wz, age, True, True)
        assert np.linalg.norm(body) == pytest.approx(np.linalg.norm(v))
        samples = wrap(yaw+wz*(age+np.arange(TICKS)*DT))
        average = np.mean(rotate(*body, samples), axis=1)
        assert angle_error(average, v) == pytest.approx(0., abs=1e-9)


def test_live_joint_rejects_double_correction():
    class Model:
        def __init__(self):
            self.s = np.zeros(8)

        def step(self, cmd, ticks):
            assert ticks == 1
            self.s[3] += cmd[2]*DT
            self.s[7] += cmd[3]*DT
            return [self.s.copy()]

    obs = np.zeros(8)
    obs[3], obs[7] = -.2, .2
    model = Model()
    v = np.array([0., .3])
    _, applied, _ = drive(model, v, obs, model.s.copy(), 5., -5.,
                          SimpleNamespace(live_joint=True))
    np.testing.assert_allclose(applied, v, atol=1e-12)
    assert np.isnan(angle_error([0., 0.], v))
