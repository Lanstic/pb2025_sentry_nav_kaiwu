"""Gazebo-only spin and Nav2 MPPI comparison. No ROS drive publishers."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from scene import GRID, RADIUS, World, rotate, wrap

HERE = Path(__file__).resolve().parent
DT = .005
TICKS = 10
PERIOD = DT*TICKS
START = 2.4
FIELDS = ('t x y yaw vx vy wz q axis_ref vx_cmd vy_cmd wz_cmd vx_body vy_body '
          'clearance cross_track axis_error phase_error velocity_error peak_speed min_gap '
          'gimbal_rate obs_age_ms stale_gate').split()


def spin(t, speed, profile, rate=5.):
    u = np.clip((t-.5)/1.2, 0., 1.)
    if profile == 'off':
        return 0.
    if u < 1. or profile == 'fixed':
        return rate*u**3
    return rate*(.8+.2*(1.-min(speed/5., 1.))**.4)


def transform(v, yaw, q, wz, age, predict, discrete=False):
    # Simulator: map -> sensor platform -> rotating base. Use a common stamp.
    ref = rotate(*v, -yaw-q)
    # Drive samples the pre-step pose at 0, 5, ..., 45 ms.
    midpoint = (PERIOD-DT)/2 if discrete else PERIOD/2
    angle = wz*(age+midpoint) if predict else 0.
    return np.array(rotate(*ref, q-angle))


def drive(arena, v, obs, s, wz, rate, opt):
    scale = float(getattr(opt, 'wheel_scale', 1.0))
    if not opt.live_joint:
        body = transform(v, obs[3], obs[7], obs[6], s[0]-obs[0], opt.predict, opt.discrete) * scale
        block = arena.step([*body, wz, rate], TICKS)
        applied = np.mean(rotate(*body, np.r_[s[3], block[:-1, 3]]), axis=1)
        return block, applied, body

    # Compare a held platform vector and a fresh joint at each physics tick.
    # The 20 Hz planner and delayed upstream measurement are unchanged.
    fake = rotate(*v, -obs[3])
    ref = rotate(*fake, -obs[7])
    block, applied, commands = [], [], []
    for _ in range(TICKS):
        body = np.array(rotate(*ref, s[7])) * scale
        applied.append(rotate(*body, s[3]))
        commands.append(body)
        s = arena.step([*body, wz, rate], 1)[0]
        block.append(s)
    return np.array(block), np.mean(applied, axis=0), np.mean(commands, axis=0)


def angle_error(a, b):
    if min(np.linalg.norm(a), np.linalg.norm(b)) < .10:
        return float('nan')
    return np.degrees(wrap(np.arctan2(a[1], a[0])-np.arctan2(b[1], b[0])))


def clip(v, cap):
    return v*min(1., cap/max(1e-9, np.linalg.norm(v)))


def configure(out):
    params = yaml.safe_load((HERE/'../../reality/mppi_chassis.yaml').read_text())
    src = params['controller_server']['ros__parameters']['FollowPath']
    inner = {k: v for k, v in src.items() if not k.startswith('approach_')
             and k not in ('plugin', 'inner_plugin')}
    cfg = {'wall_mppi': {'ros__parameters': {'controller_frequency': 1./PERIOD,
                                            'FollowPath': inner}}}
    (out/'params.yaml').write_text(yaml.safe_dump(cfg))


def costmap(world, pos):
    r = world.distance(pos[0]+GRID[None, :], pos[1]+GRID[:, None])
    return np.select([r <= .025, r <= RADIUS, r <= .65],
                     [254, 253, 252*np.exp(-3*(r-RADIUS))], 0).astype('u1')


def run(opt):
    from native import Arena, Planner
    out = opt.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    configure(out)
    world = World(opt.scene, out/'world.sdf')
    path = world.path
    (out/'scene.json').write_text(json.dumps(dict(path=path.tolist(), walls=world.boxes)))
    arena = Arena(out/'world.sdf')
    planner = Planner(out/'params.yaml')
    lag = opt.delay_ms//5
    history = [np.zeros(8)]
    v = np.zeros(2)
    rows = []
    settled = 0
    frozen = None
    ages_ms, gate_frames, stale_frames = [], 0, 0
    applied_stamps = []
    initial_yaw = None
    stale_ms = float(getattr(opt, 'stall_ms', 0.))
    stale_at = float(getattr(opt, 'stall_at', 4.))
    gate_on = bool(getattr(opt, 'freshness_gate', True))
    gate_limit = float(getattr(opt, 'freshness_limit_ms', 125.))/1000.
    yaw_drift_per_m = float(getattr(opt, 'wheel_yaw_drift_per_m', 0.))
    try:
        for k in range(800):
            s = history[-1]
            obs = history[max(0, len(history)-1-lag)]
            in_stall = stale_ms > 0 and stale_at <= s[0] < stale_at + stale_ms/1000.
            if in_stall:
                if frozen is None:
                    frozen = obs.copy()
                obs = frozen
            else:
                frozen = None
            age = max(0., float(s[0]-obs[0]))
            ages_ms.append(age*1000.)
            if age > gate_limit:
                stale_frames += 1
            if initial_yaw is None and s[0] >= START:
                initial_yaw = float(s[3])
            pos = obs[1:3]
            d = np.linalg.norm(path[-1]-pos)
            i = np.argmin(np.linalg.norm(path-pos, axis=1))
            tangent = path[min(i+10, len(path)-1)]-path[max(0, i-10)]
            axis = np.arctan2(tangent[1], tangent[0])-np.pi/2
            desired = np.zeros(2)
            gated = bool(gate_on and age > gate_limit)
            if gated:
                gate_frames += 1
            elif s[0] >= START and d > .035:
                if d < .23:
                    desired = 1.3*(path[-1]-pos)
                else:
                    desired = planner.step(np.r_[pos, obs[4:6], pos], path[i:i+98],
                                           costmap(world, pos))
            v += clip(opt.alpha*(clip(desired, .30)-v), .8*PERIOD)
            wz = spin(s[0], np.linalg.norm(v), opt.profile, opt.spin_rate)
            if gated:
                wz = 0.
            if yaw_drift_per_m:
                wz += yaw_drift_per_m * float(np.linalg.norm(v))
            rate = -s[6]+np.clip(opt.gimbal_gain*wrap(axis-s[3]-s[7]), -1.2, 1.2)
            rate = float(np.clip(rate, -opt.gimbal_max_rate, opt.gimbal_max_rate))
            block, applied, body = drive(arena, v, obs, s, wz, rate, opt)
            history.extend(block)
            applied_stamps.append((k, float(s[0])))
            end = block[-1]
            gaps = world.distance(block[:, 1], block[:, 2])-RADIUS
            cross = np.linalg.norm(path-end[1:3], axis=1).min()
            axis_err = np.degrees(wrap(end[3]+end[7]-axis))
            rows.append([*end, axis, *v, wz, *body, gaps[-1], cross, axis_err,
                         angle_error(applied, v), angle_error(end[4:6], v),
                         np.linalg.norm(block[:, 4:6], axis=1).max(), gaps.min(), rate,
                         age*1000., int(gated)])
            if gaps.min() <= 0:
                break
            still = d <= .035 and np.linalg.norm(end[4:6]) < .02 and not gated
            settled = settled+1 if still else 0
            if settled >= 10:
                break
    finally:
        arena.close()
        planner.close()
        with (out/'trace.csv').open('w') as f:
            writer = csv.writer(f)
            writer.writerow(FIELDS)
            writer.writerows(rows)
    data = np.rec.fromrecords(rows, names=FIELDS)
    a = data[data.t >= START]
    def p95(x):
        x = x[np.isfinite(x)]
        return float(np.percentile(abs(x), 95)) if len(x) else None
    metrics = dict(scene=opt.scene, profile=opt.profile, spin_rate=opt.spin_rate,
                   predict=opt.predict, live_joint=opt.live_joint,
                   gimbal_gain=opt.gimbal_gain, gimbal_max_rate=opt.gimbal_max_rate,
                   delay_ms=opt.delay_ms, discrete=opt.discrete, alpha=opt.alpha, t=end[0], settled=settled >= 10,
                   goal_m=np.linalg.norm(end[1:3]-path[-1]), gap_m=data.min_gap.min(),
                   cross95_m=p95(a.cross_track), speed_max=data.peak_speed.max(),
                   speed_mean=np.hypot(a.vx, a.vy).mean(), wz_mean=a.wz.mean(),
                   wz_max=a.wz.max(), wz_error_max=abs(a.wz-a.wz_cmd).max(),
                   axis95_deg=p95(a.axis_error), phase95_deg=p95(a.phase_error),
                   velocity95_deg=p95(a.velocity_error),
                   gimbal_rate_max=float(np.max(np.abs(data.gimbal_rate))),
                   max_age_ms=float(np.max(ages_ms)) if ages_ms else None,
                   stale_frames=stale_frames, gate_frames=gate_frames,
                   localization_pass=bool((np.max(ages_ms) if ages_ms else 0.) <=
                                          gate_limit*1000.),
                   yaw_drift_total_deg=float(np.degrees(wrap(end[3]-initial_yaw)))
                   if initial_yaw is not None else None,
                   wheel_scale=float(getattr(opt, 'wheel_scale', 1.0)),
                   wheel_yaw_drift_per_m=yaw_drift_per_m,
                   stall_ms=stale_ms, stall_at=stale_at,
                   freshness_limit_ms=gate_limit*1000.)
    (out/'summary.json').write_text(json.dumps(metrics, indent=2, allow_nan=False)+'\n')
    print(metrics)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', choices=('parallel', 'inner', 'outer', 'obstacle'))
    parser.add_argument('out', type=Path)
    parser.add_argument('--profile', choices=('off', 'fixed', 'curve'), default='fixed')
    parser.add_argument('--spin-rate', type=float, default=5.)
    parser.add_argument('--gimbal-gain', type=float, default=7.)
    parser.add_argument('--gimbal-max-rate', type=float, default=8.)
    parser.add_argument('--delay-ms', choices=range(0, 201, 5), type=int, default=40)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live-joint', action='store_true')
    mode.add_argument('--predict', action='store_true')
    parser.add_argument('--discrete', action='store_true')
    parser.add_argument('--alpha', type=float, default=1.)
    parser.add_argument('--stall-ms', type=float, default=0.)
    parser.add_argument('--stall-at', type=float, default=4.)
    parser.add_argument('--freshness-limit-ms', type=float, default=125.)
    parser.add_argument('--no-freshness-gate', dest='freshness_gate',
                        action='store_false', default=True)
    parser.add_argument('--wheel-yaw-drift-per-m', type=float, default=0.)
    parser.add_argument('--wheel-scale', type=float, default=1.)
    args = parser.parse_args()
    if (not 0 < args.alpha <= 1 or not 0 < args.spin_rate <= 5.
            or (args.discrete and not args.predict)):
        parser.error('alpha must be in (0,1], spin rate in (0,5] and --discrete requires --predict')
    run(args)
