"""Checks for the gimbal aim-step proxy used to bound relative rate needs."""
from gimbal_aim_step import run_step


def test_relative_cap_below_spin_plus_correction_blocks_one_direction():
    blocked = run_step(3.0, 3.0, -60.0)
    assert not blocked['reached']
    assert blocked['max_abs_axis_rate_rad_s'] == 0.0
    assert blocked['final_error_deg'] < -50.0


def test_cap_above_spin_plus_correction_reaches_symmetrically():
    for deg in (60.0, -60.0):
        r = run_step(4.5, 3.0, deg)
        assert r['reached']
        assert r['settle_time_s'] < 1.3
        assert r['max_abs_axis_rate_rad_s'] <= 1.2 + 1e-6
        assert abs(r['final_error_deg']) < 1e-3


def test_cap_between_spin_and_full_correction_is_asymmetric():
    slow = run_step(4.0, 3.0, -60.0)
    full = run_step(4.0, 3.0, 60.0)
    assert slow['reached'] and full['reached']
    assert slow['settle_time_s'] > full['settle_time_s']
    assert slow['max_abs_axis_rate_rad_s'] < full['max_abs_axis_rate_rad_s']
