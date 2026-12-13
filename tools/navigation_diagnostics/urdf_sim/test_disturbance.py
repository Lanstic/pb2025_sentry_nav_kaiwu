from dataclasses import asdict
import numpy as np
from disturbance import Faults, Delay, SCENES, cases, clearance, rays, noise, cross_track


def test_one_variable():
    baseline = asdict(Faults())
    previous = baseline
    for name, item in cases().items():
        current = asdict(item)
        if name == 'base':
            continue
        if name == 'mix_odom_ms':
            previous = asdict(cases()['spin'])
        if not name.startswith('mix'):
            previous = baseline
        assert sum(current[k] != previous[k] for k in current) == 1
        previous = current


def test_delay_preserves_source():
    q = Delay()
    seen = []
    q.send(1., 100., seen.append, 'first')
    q.send(1.01, 0., seen.append, 'second')
    q.flush(1.02)
    assert seen == ['second']
    q.flush(1.11)
    assert seen == ['second', 'first']


def test_geometry():
    wall = SCENES['wall'][0]
    assert abs(clearance([0., 0.], wall) - .2) < .001
    blocks = SCENES['corner'][0]
    assert clearance([.7, .4], blocks) < 0
    assert clearance([0., 0.], blocks) > 0
    assert cross_track(np.array([[.5, .1]]), np.array([[0., 0.], [1., 0.]]))[0] == .1
    hits = rays(np.array([0., .15]), wall)
    assert abs(hits[90] - .45) < 1e-6


def test_repeatability():
    a = noise(17, 3, Faults(xy_mm=15))
    b = noise(17, 3, Faults(xy_mm=15, yaw_rad=.02))
    assert np.allclose(a[:2], b[:2]) and a[2] == 0 and b[2] != 0
    assert not noise(17, 4, Faults()).any()


def test_gate_report():
    from score import report
    rows = [dict(t=t, x=.96, y=0., yaw=0., v=0., w=0., cmd=0., cmd_w=0.,
                 status=4, accepted=int(t>=1.), raw=.2, gap=.1, stale=0, visible=5,
                 possible=10, odom_ms=1., tf_ms=1., cloud_ms=1., age_ms=40., error=.04)
            for t in np.arange(0, 1.6, .02)]
    plan = np.array([[0., 0.], [.97, 0.]])
    def score():
        return report(rows, np.array([1., 0.]), plan, 0, None)
    assert score()['passed']
    rows[20]['v'] = .31
    assert score()['gate_false_positive'] and score()['v_excess']==1
    rows[20]['v'] = 0.
    rows[20]['gap'] = -.001
    assert score()['outcome']=='contact' and not score()['passed']
    rows[20]['gap'] = .1
    rows[-1]['x'] = 1.03
    assert 'overshoot' in score()['failures']
    for row in rows:
        row.update(status=0, accepted=0)
    assert score()['result_m'] is None and 'early' not in score()['failures']
