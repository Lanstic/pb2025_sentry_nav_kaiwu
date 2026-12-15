#!/usr/bin/env python3
"""Gimbal yaw target-step proxy for auto-aim acquisition and relative-rate limit.

Uses the same simplified actuator law as full_chain_lab/spin_nav:
    rel_rate = clip(-spin + clip(gain * err, +/-corr), +/-cap)
    base_yaw += spin * dt
    joint += rel_rate * dt
    lidar_abs = base_yaw + joint

The inner corr limit (1.2 rad/s) is the existing plant's absolute yaw
correction authority; the outer cap is the relative gimbal-rate ceiling under
test. This is a proxy, not a firmware GYRO/PID or motor model.
"""
import argparse
import csv
from pathlib import Path

import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def run_step(cap, spin, step_deg, gain=8.0, corr=1.2, dt=.005,
             duration=4.0, tol_deg=2.0, hold_s=.2):
    target = float(wrap(np.radians(step_deg)))
    base = 0.0
    joint = 0.0
    tol = np.radians(tol_deg)
    t = 0.0
    first_in = None
    settle_t = None
    in_since = None
    max_err = 0.0
    max_rel = 0.0
    max_abs = 0.0
    while t < duration + 1e-9:
        lidar = base + joint
        err = float(wrap(target - lidar))
        max_err = max(max_err, abs(err))
        if abs(err) <= tol:
            if first_in is None:
                first_in = t
            if in_since is None:
                in_since = t
            if settle_t is None and t - in_since >= hold_s:
                settle_t = t
        else:
            in_since = None
        rel_rate = float(np.clip(-spin + np.clip(gain * err, -corr, corr),
                                 -cap, cap))
        max_rel = max(max_rel, abs(rel_rate))
        max_abs = max(max_abs, abs(spin + rel_rate))
        # advance one tick
        base = float(wrap(base + spin * dt))
        joint += rel_rate * dt
        t += dt
    err_final = float(wrap(target - (base + joint)))
    # max absolute yaw rate is |spin + rel_rate|; recompute in a second pass
    # is unnecessary at steady state but keep the metric conservative above.
    return dict(cap_rad_s=cap, spin_rad_s=spin, step_deg=step_deg,
                first_within_tol_s=first_in, settle_time_s=settle_t,
                final_error_deg=float(np.degrees(err_final)),
                max_abs_error_deg=float(np.degrees(max_err)),
                max_abs_rel_rate_rad_s=max_rel,
                max_abs_axis_rate_rad_s=max_abs,
                reached=settle_t is not None)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out', type=Path)
    ap.add_argument('--caps', default='3,4,4.5,5,6,8')
    ap.add_argument('--spins', default='0,3')
    ap.add_argument('--steps', default='60,-60')
    ap.add_argument('--gain', type=float, default=8.0)
    ap.add_argument('--corr', type=float, default=1.2)
    ap.add_argument('--duration', type=float, default=4.0)
    args = ap.parse_args()
    caps = [float(x) for x in args.caps.split(',')]
    spins = [float(x) for x in args.spins.split(',')]
    steps = [float(x) for x in args.steps.split(',')]
    rows = []
    for cap in caps:
        for spin in spins:
            for step in steps:
                rows.append(run_step(cap, spin, step, gain=args.gain,
                                     corr=args.corr, duration=args.duration))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == '__main__':
    main()
