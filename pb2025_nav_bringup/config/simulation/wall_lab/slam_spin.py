"""Real-bag driven Gazebo + Point-LIO mapping/localization experiment.

One motion run records Gazebo truth, real-bag ray-pattern scans, Point-LIO
poses and the production self-filter ground classifier. Offline variants then
change exactly one factor at a time: self-filter mode, TF registration delay,
or timestamp-predicted registration. No ROS drive topic is published.
"""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
import yaml

from scene import RADIUS, World, patterns, rotate, wrap
from native import Arena
from lio import Lio
from slam_map import (
    OccupancyMap, PROJECT_Z_MAX, PROJECT_Z_MIN, delayed_pose, filter_points,
    map_metrics, map_shift, predict_pose, project_scan, transform_points,
)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
WARM = 32
DT = .005
TICKS = 10

VARIANTS = [
    ('raw', 'raw', 40, False, 1, PROJECT_Z_MIN),
    ('cylinder', 'cylinder', 40, False, 1, PROJECT_Z_MIN),
    ('ground', 'ground', 40, False, 1, PROJECT_Z_MIN),
    ('full', 'full', 40, False, 1, PROJECT_Z_MIN),
    ('full_hits3', 'full', 40, False, 3, PROJECT_Z_MIN),
    ('full_hits5', 'full', 40, False, 5, PROJECT_Z_MIN),
    ('full_gate00', 'full', 40, False, 1, 0.),
    ('full_gate01', 'full', 40, False, 1, .01),
    ('full_gate015', 'full', 40, False, 1, .015),
    ('full_gate02', 'full', 40, False, 1, .02),
    ('full_gate03', 'full', 40, False, 1, .03),
    ('full_d0', 'full', 0, False, 1, PROJECT_Z_MIN),
    ('full_d80', 'full', 80, False, 1, PROJECT_Z_MIN),
    ('full_d40_pred', 'full', 40, True, 1, PROJECT_Z_MIN),
    ('full_d80_pred', 'full', 80, True, 1, PROJECT_Z_MIN),
]


def low_mask(points, world):
    mask = np.zeros(len(points), bool)
    for x, y, X, Y, h in world.low_boxes:
        mask |= ((points[:, 0] >= x - .05) & (points[:, 0] <= X + .05) &
                 (points[:, 1] >= y - .05) & (points[:, 1] <= Y + .05) &
                 (points[:, 2] > .01) & (points[:, 2] <= h + .02))
    return mask


def drive_one_tick(arena, state, path, speed, spin_rate, gimbal_gain, gimbal_max_rate=3.,
                   yaw_drift_per_m=0., gimbal_mode='tangent', gimbal_search_rate=2*np.pi/4.):
    pos = state[1:3]
    i = int(np.argmin(np.linalg.norm(path - pos, axis=1)))
    tangent = path[min(i+10, len(path)-1)] - path[max(0, i-10)]
    if np.linalg.norm(tangent) < 1e-9:
        tangent = path[-1] - path[0]
    tangent = tangent / np.linalg.norm(tangent)
    axis = np.arctan2(tangent[1], tangent[0]) - np.pi/2
    remaining = np.linalg.norm(path[-1] - pos)
    moving = remaining > .05 and speed > 0.
    world_v = tangent * (speed if moving else 0.)
    body = np.array(rotate(*world_v, -state[3]))
    spin = (spin_rate if moving else 0.)
    if moving and yaw_drift_per_m:
        spin += yaw_drift_per_m * speed
    if moving:
        if gimbal_mode == 'tangent':
            # 光轴跟踪路径切线（旧实验的云台独立控制）
            rate = -state[6] + np.clip(
                gimbal_gain*wrap(axis-state[3]-state[7]), -1.2, 1.2)
        elif gimbal_mode == 'hold':
            # 仅抵消底盘自转，保持云台世界朝向
            rate = -state[6]
        elif gimbal_mode == 'reverse-search':
            # 自瞄巡敌：云台世界 yaw 以 -gimbal_search_rate 匀速整圈反转，
            # 与底盘正向小陀螺相反；关节相对速率需叠加底盘转速。
            rate = -abs(gimbal_search_rate) - state[6]
        else:
            raise ValueError(f'unknown gimbal mode: {gimbal_mode}')
        rate = float(np.clip(rate, -gimbal_max_rate, gimbal_max_rate))
    else:
        rate = 0.0
    return arena.step([*body, spin, rate], 1)[0], moving, axis


def percentiles(values, *qs):
    a = np.asarray(values, float)
    a = a[np.isfinite(a)]
    if not len(a):
        return [None for _ in qs]
    return [float(np.percentile(a, q)) for q in qs]


def run(opt):
    out = opt.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    tools = ROOT / 'tools'
    sys.path.insert(0, str(tools))
    from pointcloud_self_filter import ground_mask

    world = World(opt.scene, out/'world.sdf')
    path = world.path
    (out/'scene.json').write_text(json.dumps(
        dict(path=path.tolist(), walls=world.boxes, low_boxes=world.low_boxes)))
    params = yaml.safe_load((HERE/'params.yaml').read_text())
    (out/'run.yaml').write_text(yaml.safe_dump(params))

    noise, imu, delays = (np.random.default_rng(opt.seed+i) for i in range(3))
    frames, state_ticks = [], []
    stamps_delivered = []
    try:
        arena = Arena(out/'world.sdf')
        lio = Lio(opt.lio, out/'run.yaml', out)
        try:
            lio.start()
            state = np.zeros(8)
            for k, pattern in enumerate(patterns(opt.bag)):
                if k >= opt.frames:
                    break
                t = (k+1-WARM)*.05
                states = [state]
                moving = False
                for _ in range(TICKS):
                    nxt, moving, _ = drive_one_tick(
                        arena, states[-1], path,
                        opt.speed if t >= 0 else 0.,
                        opt.spin_rate if t >= 0 else 0., opt.gimbal_gain,
                        opt.gimbal_max_rate,
                        float(getattr(opt, 'wheel_yaw_drift_per_m', 0.)),
                        getattr(opt, 'gimbal_mode', 'tangent'),
                        getattr(opt, 'gimbal_search_rate', 2*np.pi/4.))
                    states.append(nxt)
                states = np.array(states)
                state = states[-1]
                scan, counts = world.scan(states, pattern, noise, False)
                p = lio.observe(k, states, scan, imu, compensate=False)
                if p is not None:
                    startup_ms = float(getattr(opt, 'startup_stale_ms', 0.))
                    gap_ms = float(getattr(opt, 'pose_gap_ms', 0.))
                    gap_at = float(getattr(opt, 'pose_gap_at', 2.0))
                    if (startup_ms > 0 and 0. <= t < startup_ms/1000.):
                        p = None
                    elif gap_ms > 0 and gap_at <= t < gap_at + gap_ms/1000.:
                        p = None
                if p is not None:
                    stamps_delivered.append((k, float(p[0])))
                frames.append(dict(
                    k=k, t=t, points=scan[1][::opt.scan_stride].copy(),
                    p=None if p is None else np.asarray(p, float),
                    counts=counts, moving=moving))
                state_ticks.extend(states[1:])
        finally:
            lio.close()
        arena.close()
    except Exception:
        arena = None
        raise

    h = np.asarray(state_ticks, float)
    if not len(h):
        raise RuntimeError('no Gazebo states recorded')
    order = np.argsort(h[:, 0])
    h = h[order]
    chassis_unwrap = np.unwrap(h[:, 3])
    truth_lidar_yaw = chassis_unwrap + h[:, 7]
    truth_base_yaw = chassis_unwrap

    def truth_at(stamp):
        x = float(np.interp(stamp, h[:, 0], h[:, 1]))
        y = float(np.interp(stamp, h[:, 0], h[:, 2]))
        yaw = float(np.interp(stamp, h[:, 0], truth_lidar_yaw))
        base = float(np.interp(stamp, h[:, 0], truth_base_yaw))
        joint = float(np.interp(stamp, h[:, 0], h[:, 7]))
        return x, y, yaw, base, joint

    # LIO history in the Point-LIO timestamp frame (unwrapped yaw).
    pose_hist, prev_raw = [], None
    for fr in frames:
        p = fr['p']
        if p is None:
            continue
        raw = float(p[3])
        if prev_raw is None:
            yaw_u = raw
        else:
            yaw_u = pose_hist[-1][3] + wrap(raw - prev_raw)
        prev_raw = raw
        pose_hist.append((float(p[0]), float(p[1]), float(p[2]), yaw_u))

    # Frames after motion starts are used for both localization and mapping.
    active = [fr for fr in frames if fr['t'] >= 0]
    delivered = [fr for fr in active if fr['p'] is not None]
    if not delivered:
        raise RuntimeError('no Point-LIO output after warmup')
    loc_err, loc_jump, yaw_errs, base_errs = [], [], [], []
    trace_rows = []
    prev_err = None
    for fr in active:
        p = fr['p']
        if p is None:
            trace_rows.append([fr['t'], '', '', '', '', '', '', '', '', '', ''])
            continue
        tx, ty, tyaw, tbase, tjoint = truth_at(float(p[0]))
        err = np.array([float(p[1])-tx, float(p[2])-ty])
        loc_err.append(float(np.linalg.norm(err)))
        if prev_err is not None:
            loc_jump.append(float(np.linalg.norm(err-prev_err)))
        prev_err = err
        yaw_errs.append(abs(np.degrees(wrap(float(p[3])-tyaw))))
        base_est = wrap(float(p[3])-tjoint)
        base_errs.append(abs(np.degrees(wrap(base_est-tbase))))
        trace_rows.append([fr['t'], float(p[0]), tx, ty, tyaw, float(p[1]), float(p[2]),
                           float(p[3]), tjoint, float(np.linalg.norm(err)),
                           abs(np.degrees(wrap(float(p[3])-tyaw)))])
    gaps = np.diff([stamp for _, stamp in stamps_delivered])
    active_times = [fr['t'] for fr in active]
    moving_mask = (h[:, 0] >= (WARM*.05)) if active_times else np.zeros(len(h), bool)
    spin = h[moving_mask, 6]
    axis_err = []
    for row in h[moving_mask]:
        pos = row[1:3]
        i = int(np.argmin(np.linalg.norm(path - pos, axis=1)))
        tangent = path[min(i+10, len(path)-1)] - path[max(0, i-10)]
        if np.linalg.norm(tangent) < 1e-9:
            tangent = path[-1] - path[0]
        axis_target = float(np.arctan2(tangent[1], tangent[0]) - np.pi/2)
        axis_err.append(abs(np.degrees(wrap(float(row[3]) + float(row[7]) - axis_target))))
    axis_err = np.asarray(axis_err, float)
    # 实际云台关节/世界 yaw 速率（来自 Gazebo 真值状态）
    if len(h) > 1:
        ht = h[:, 0]
        hjoint = np.unwrap(h[:, 7])
        hworld = np.unwrap(h[:, 3] + h[:, 7])
        dht = np.diff(ht)
        valid_dt = dht > 1e-6
        joint_rate = np.diff(hjoint)[valid_dt] / dht[valid_dt]
        world_rate = np.diff(hworld)[valid_dt] / dht[valid_dt]
        mid_t = 0.5*(ht[:-1] + ht[1:])[valid_dt]
        active_rate = mid_t >= (WARM*.05)
        joint_rate = joint_rate[active_rate]
        world_rate = world_rate[active_rate]
    else:
        joint_rate = world_rate = np.asarray([], float)
    if len(h):
        moving_indices = h[:, 0] >= (WARM*.05)
        gimbal_world_sweep_deg = (
            float(np.degrees(np.unwrap(h[moving_indices, 3] + h[moving_indices, 7])[-1]
                             - np.unwrap(h[moving_indices, 3] + h[moving_indices, 7])[0]))
            if moving_indices.any() else 0.)
    else:
        gimbal_world_sweep_deg = 0.
    max_gap_ms = round(1000*float(gaps.max()) if len(gaps) else 0., 2)
    loc_pass = bool(len(delivered) == len(active) and max_gap_ms <= 125.)
    localization = dict(
        frames=len(active), lost=int(len(active)-len(delivered)),
        max_gap_ms=max_gap_ms, localization_pass=loc_pass,
        pos95=percentiles(loc_err, 95)[0], posmax=percentiles(loc_err, 100)[0],
        jump_max=percentiles(loc_jump, 100)[0],
        yaw95=percentiles(yaw_errs, 95)[0], base95=percentiles(base_errs, 95)[0],
        spin_mean=float(spin.mean()) if len(spin) else 0.,
        spin_max=float(spin.max()) if len(spin) else 0.,
        gimbal_axis95_deg=percentiles(axis_err, 95)[0],
        gimbal_mode=getattr(opt, 'gimbal_mode', 'tangent'),
        gimbal_search_rate=float(getattr(opt, 'gimbal_search_rate', 0.)),
        gimbal_joint_rate_mean=float(joint_rate.mean()) if len(joint_rate) else 0.,
        gimbal_joint_rate_min=float(joint_rate.min()) if len(joint_rate) else 0.,
        gimbal_joint_rate_max=float(joint_rate.max()) if len(joint_rate) else 0.,
        gimbal_world_rate_mean=float(world_rate.mean()) if len(world_rate) else 0.,
        gimbal_world_rate_min=float(world_rate.min()) if len(world_rate) else 0.,
        gimbal_world_rate_max=float(world_rate.max()) if len(world_rate) else 0.,
        gimbal_world_sweep_deg=gimbal_world_sweep_deg,
    )

    variants = {}
    for name, mode, delay_ms, predict, min_hits, z_min in VARIANTS:
        variants[name] = dict(
            filter=mode, tf_delay_ms=delay_ms, predict=predict, min_hits=min_hits,
            z_min=z_min, shifts=[], margins=[], warnings=0, kept=[], cyl_removed=0,
            ground_removed=0, low_total=0, low_kept=0,
            occ=OccupancyMap(min_hits=min_hits), truth_xy=[])

    for fr in active:
        p = fr['p']
        if p is None:
            continue
        stamp = float(p[0])
        tx, ty, tyaw, _, _ = truth_at(stamp)
        truth_pose = (tx, ty, tyaw)
        raw_pts = fr['points']
        lm = low_mask(transform_points(raw_pts, truth_pose), world)
        for name, mode, delay_ms, predict, min_hits, z_min in VARIANTS:
            var = variants[name]
            keep, stats = filter_points(raw_pts, mode, ground_mask)
            kept = raw_pts[keep]
            var['kept'].append(len(kept))
            var['cyl_removed'] += stats['cylinder_removed']
            var['ground_removed'] += stats['ground_removed']
            var['low_total'] += int(lm.sum())
            var['low_kept'] += int((lm & keep).sum())
            pose_arr = (predict_pose(pose_hist, stamp, delay_ms/1000.)
                        if predict else delayed_pose(pose_hist, stamp, delay_ms/1000.))
            pose = (float(pose_arr[0]), float(pose_arr[1]), float(pose_arr[2]))
            if len(kept):
                var['shifts'].append(float(np.percentile(
                    map_shift(kept, pose, truth_pose), 95)))
            proj = kept[project_scan(kept, z_min, PROJECT_Z_MAX)]
            if len(proj):
                world_pts = transform_points(proj, pose)
                var['occ'].mark(world_pts)
            margin = var['occ'].extent_margin((tx, ty))
            var['margins'].append(margin)
            if margin < 0:
                var['warnings'] += 1
            var['truth_xy'].append((tx, ty))

    rows = []
    for name, mode, delay_ms, predict, min_hits, z_min in VARIANTS:
        var = variants[name]
        mm = map_metrics(world, path, var['occ'], robot_xy=var['truth_xy'])
        mm['min_bound_margin_m'] = float(min(var['margins']))
        mm['final_bound_margin_m'] = float(var['margins'][-1]) if var['margins'] else None
        mm['bounds_warnings'] = var['warnings']
        shift95 = percentiles(var['shifts'], 95)[0]
        shiftmax = percentiles(var['shifts'], 100)[0]
        row = dict(
            variant=name, filter=mode, tf_delay_ms=delay_ms, predict=predict,
            min_hits=min_hits, project_z_min=z_min,
            spin_rate=opt.spin_rate, scene=opt.scene, seed=opt.seed,
            scan_stride=opt.scan_stride,
            pose_gap_ms=float(getattr(opt, 'pose_gap_ms', 0.)),
            pose_gap_at=float(getattr(opt, 'pose_gap_at', 2.0)),
            startup_stale_ms=float(getattr(opt, 'startup_stale_ms', 0.)),
            wheel_yaw_drift_per_m=float(getattr(opt, 'wheel_yaw_drift_per_m', 0.)),
            yaw_drift_total_deg=float(np.degrees(wrap(float(h[-1, 3]) - float(h[0, 3])))) if len(h) else None,
            input_points_mean=float(np.mean(
                [len(fr['points']) for fr in active])),
            **localization,
            kept_points_mean=float(np.mean(var['kept'])) if var['kept'] else 0.,
            cylinder_removed_total=var['cyl_removed'],
            ground_removed_total=var['ground_removed'],
            low_points_total=var['low_total'], low_points_kept=var['low_kept'],
            low_kept_ratio=(var['low_kept']/var['low_total']) if var['low_total'] else None,
            map_shift95_m=shift95, map_shift_max_m=shiftmax, **mm)
        rows.append(row)

    keys = list(rows[0].keys())
    with (out/'metrics.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=keys, lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k: ('' if v is None else v) for k, v in row.items()})
    (out/'summary.json').write_text(json.dumps(rows, indent=2, allow_nan=False)+'\n')
    with (out/'trace.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['t', 'stamp', 'truth_x', 'truth_y', 'truth_yaw',
                         'lio_x', 'lio_y', 'lio_yaw', 'joint', 'pos_err', 'yaw_err_deg'])
        writer.writerows(trace_rows)
    for row in rows:
        print(json.dumps(row), flush=True)
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--scene',
                        choices=('low', 'low_chain', 'outer', 'chain_outer', 'chain_obstacle'),
                        default='low')
    parser.add_argument('--spin-rate', type=float, default=3.)
    parser.add_argument('--speed', type=float, default=.20)
    parser.add_argument('--gimbal-gain', type=float, default=8.)
    parser.add_argument('--gimbal-max-rate', type=float, default=3.)
    parser.add_argument('--gimbal-mode', choices=('tangent', 'hold', 'reverse-search'),
                        default='tangent')
    parser.add_argument('--gimbal-search-rate', type=float, default=2*np.pi/4.,
                        help='reverse-search 云台世界 yaw 扫描角速率幅值，默认 4s/圈')
    parser.add_argument('--frames', type=int, default=300)
    parser.add_argument('--scan-stride', type=int, default=8)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--lio', type=Path, required=True)
    parser.add_argument('--pose-gap-ms', type=float, default=0.)
    parser.add_argument('--pose-gap-at', type=float, default=2.0)
    parser.add_argument('--startup-stale-ms', type=float, default=0.)
    parser.add_argument('--wheel-yaw-drift-per-m', type=float, default=0.)
    args = parser.parse_args()
    if not (0 <= args.spin_rate <= 5. and 0 < args.speed <= .30 and
            args.frames <= 330 and args.scan_stride >= 1):
        parser.error('invalid spin/speed/frames/stride')
    if args.gimbal_search_rate <= 0:
        parser.error('gimbal-search-rate must be positive')
    run(args)
