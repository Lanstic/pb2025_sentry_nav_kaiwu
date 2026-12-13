"""Offline only. Compare timestamped planar feedback with a measured segment."""
import argparse
import math
from pathlib import Path
import sqlite3

import numpy as np
from scipy.integrate import cumulative_trapezoid


def projected_xy(w0, w1, w2, w3):
    """Four tangential wheel speeds in m/s, diagonal rolling directions."""
    return np.array([-w0+w1+w2-w3, -w0-w1+w2+w3]) / (2*math.sqrt(2))


def lattice(values, radius, unit=.0004158097489034945):
    """Count nonzero feedback values compatible with integer RPM sums."""
    z = np.asarray(values)
    ticks = z[np.abs(z) > 1e-5] * (4*radius/unit)
    return int(np.sum(np.abs(ticks-np.rint(ticks)) < .003)), len(ticks)


def advance(samples, start, end, scale=1.):
    """Integrate body twist in the starting chassis frame; never scale yaw."""
    t = samples[:, 0]
    if (len(t) < 2 or not np.isfinite(samples).all() or not np.isfinite(scale)
            or scale <= 0 or not t[0] <= start < end <= t[-1]
            or np.any(np.diff(t) <= 0)):
        raise ValueError('invalid feedback window')
    left = np.searchsorted(t, start, 'right') - 1
    right = np.searchsorted(t, end) + 1
    if np.max(np.diff(t[left:right])) >= .1:
        raise ValueError('feedback gap')
    times = np.r_[start, t[(t > start) & (t < end)], end]
    vx, vy, wz = [np.interp(times, t, y) for y in samples[:, 1:4].T]
    angle = cumulative_trapezoid(wz, times, initial=0.)
    # Piecewise constant mean body velocity and exact circular arc per interval.
    v = vx + 1j*vy
    mean = (v[:-1]+v[1:])/2
    arc = np.sinc(np.diff(angle)/(2*np.pi))*np.exp(.5j*(angle[1:]+angle[:-1]))
    dp = np.sum(mean*arc*np.diff(times))*scale
    return np.array([dp.real, dp.imag, angle[-1]])


def read_bag(path):
    from geometry_msgs.msg import Twist
    from rclpy.serialization import deserialize_message

    db = sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True)
    rows = []
    try:
        sql = """SELECT m.timestamp,m.data FROM messages m
                 JOIN topics t ON t.id=m.topic_id
                 WHERE t.name='/serial/robot_motion' AND t.type='geometry_msgs/msg/Twist'
                 ORDER BY m.id"""
        for ns, raw in db.execute(sql):
            m = deserialize_message(raw, Twist)
            rows.append((ns*1e-9, m.linear.x, m.linear.y, m.angular.z))
    finally:
        db.close()
    if not rows:
        raise ValueError('no robot_motion records')
    return np.asarray(rows)


def report(w, start, end, distance):
    for r in (.223, .45):
        print('angular lattice', r, lattice(w[:, 3], r))
    raw = advance(w, start, end)
    adjusted = advance(w, start, end, math.sqrt(2))
    for name, step in [('raw', raw), ('diagonal projection', adjusted)]:
        span = np.linalg.norm(step[:2])
        print(name, 'm', round(span, 6), 'yaw_deg', round(math.degrees(step[2]), 4),
              'distance residual mm', round(1000*(span-distance), 3))
    sensitivity = [np.linalg.norm(advance(w, start+d, end+d)[:2])
                   for d in np.arange(-100, 101, 5)*.001]
    print('time shift +/-100ms, distance range m', min(sensitivity), max(sensitivity))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('db3', type=Path)
    p.add_argument('start', type=float, help='window start in epoch seconds')
    p.add_argument('end', type=float, help='window end in epoch seconds')
    p.add_argument('reference_m', type=float, help='measured displacement norm')
    args = p.parse_args()
    report(read_bag(args.db3), args.start, args.end, args.reference_m)
