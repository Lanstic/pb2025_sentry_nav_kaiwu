"""Headless Gazebo + Point-LIO + Nav2 MPPI, with no hardware transport."""
import argparse
import json
import os
from pathlib import Path
import time
from contextlib import ExitStack

import numpy as np
import yaml

from scene import CASES, GLOBAL, HERE, RADIUS, World, patterns, rotate, wrap
from native import Arena, Planner
from lio import Lio
from consistency import InnovationGate, PriorFix

WARM = 32
FIELDS = ('t x y speed spin gimbal lio_stamp lio_x lio_y lio_yaw err jump yaw_err '
          'goal_err clearance global_margin age nx ny nz raw_missing received '
          'mppi_ms cov goal_range base_err raw_err held fused_x fused_y innovation halted').split()


def score(rows):
    r = dict(zip(FIELDS, np.array(rows).T))
    valid = r['received'] > 0
    moving = r['speed'] > .35
    def metric(key, quantile=100, mask=valid):
        a = r[key][mask]
        return round(float(np.percentile(a, quantile)), 5) if len(a) else None

    gaps = np.diff(r['lio_stamp'][valid])
    def trigger(key, threshold):
        idx = np.where(r[key] > threshold)[0]
        if not len(idx):
            return None
        i = idx[0]
        return [round(r[k][i], 4) for k in ('t', 'x', 'y')]

    result = dict(
        duration=rows[-1][0], frames=len(rows), raw_missing=int(sum(r['raw_missing'])),
        lost=int(sum(~valid)), max_gap_ms=round(max(gaps, default=0)*1000, 2),
        pos95=metric('err', 95), posmax=metric('err'), jump=metric('jump'),
        yaw95=metric('yaw_err', 95), aim95=metric('goal_err', 95, moving),
        base95=metric('base_err', 95), cov=metric('cov'),
        speed95=metric('speed', 95), fast_s=round(.05*sum(r['speed'] >= .54), 2),
        spin95=metric('spin', 95), spin_fast_s=round(.05*sum((r['spin'] >= 4.8) & (r['speed'] >= .54)), 2),
        wall=round(min(r['clearance']), 5), edge=round(min(r['global_margin']), 5),
        mppi95_ms=metric('mppi_ms', 95), age_max_ms=round(1000*max(r['age']), 2),
        degenerate_frames=int(sum(np.minimum(r['nx'], r['ny']) < 30)),
        first_jump=trigger('jump', .05), first_error=trigger('err', .10),
        first_stale=trigger('age', .125), remaining=round(r['goal_range'][-1], 4),
        raw_max=metric('raw_err'), held_s=round(sum(r['held'])*.05, 2),
        first_hold=trigger('held', .5), held_end=bool(r['held'][-1]),
        halted_at=trigger('halted', .5), end_speed=round(r['speed'][-1], 5),
        end_spin=round(r['spin'][-1], 5), wall_at=round(r['t'][np.argmin(r['clearance'])], 3))
    return result


def run(case, mode, seed, root, exe, bag):
    out = root/f'{case}-{mode}-{seed}'
    out.mkdir(parents=True, exist_ok=False)
    world = World(case, out/'world.sdf')
    params = yaml.safe_load((HERE/'params.yaml').read_text())
    if mode in ('input', 'input_gate', 'input_lever'):
        params['point_lio']['ros__parameters']['use_imu_as_input'] = True
    if mode == 'weight':
        params['point_lio']['ros__parameters']['mapping']['imu_meas_acc_cov'] = .01
    if mode == 'voxel':
        params['point_lio']['ros__parameters']['filter_size_surf'] = .10
    if mode == 'dense':
        params['point_lio']['ros__parameters']['point_filter_num'] = 4
    if mode in ('cost', 'cost8', 'cost8_gain'):
        params['wall_mppi']['ros__parameters']['FollowPath']['CostCritic']['cost_weight'] = 6. if mode == 'cost' else 8.
    config = out/'run.yaml'
    config.write_text(yaml.safe_dump(params))
    noise, imu, delays = (np.random.default_rng(seed+i) for i in range(3))
    with ExitStack() as stack:
        arena = Arena(out/'world.sdf')
        stack.callback(arena.close)
        planner = Planner(config)
        stack.callback(planner.close)
        lio = Lio(exe, config, out)
        stack.callback(lio.close)
        lio.start()
        rows, history = [], [np.zeros(8)]
        gate = InnovationGate()
        prior = PriorFix(world.boxes)
        still = 0
        fix_times = []
        enc_rng = np.random.default_rng(seed+3)
        prev, last, error = None, None, None
        queue = np.zeros((30, 4))
        target = world.path[-1]
        stopped = held_frames = 0
        halted = False
        for k, pattern in enumerate(patterns(bag)):
            t = (k+1-WARM)*.05
            # A 10-step frame can straddle two actuation times.
            cuts = [0, *list(np.flatnonzero(np.any(np.diff(queue[:10], axis=0), axis=1))+1), 10]
            states = np.vstack([history[-1], *[arena.step(queue[i], j-i)
                                                 for i, j in zip(cuts, cuts[1:])]])
            queue = np.vstack([queue[10:], np.tile(queue[-1], (10, 1))])
            history.extend(states[1:])
            s = states[-1]
            if abs(s[0]-(k+1)*.05) > 1e-6:
                raise RuntimeError('Gazebo clock mismatch')
            degraded = (case == 'plane' and 1.8 <= t < 3.6) or (case == 'blocked' and t >= 1.8)
            scan, counts = world.scan(states, pattern, noise, degraded)
            p = lio.observe(k, states, scan, imu, mode in ('lever', 'input_lever'))
            if t < 0:
                continue
            delivered = p is not None and not (case == 'gap' and 3.2 <= t < 3.45)
            if delivered:
                last = p
            if last is None:
                raise RuntimeError('No initialized LIO output after warmup')
            # State comparison uses scan-end stamp, not receive time.
            h = np.array(history)
            stamp, x, y, yaw, z, cov = last
            truth = np.array([np.interp(stamp, h[:, 0], h[:, j]) for j in (1, 2)])
            joint = np.interp(stamp, h[:, 0], h[:, 7])
            base = np.interp(stamp, h[:, 0], np.unwrap(h[:, 3]))
            # Joint encoder sampled every 20 ms. Three ms transport makes
            # the newest observable sample strictly older than the control tick.
            enc = h[::4]
            j_feedback = np.interp(stamp, enc[:, 0], enc[:, 7])
            base_est = yaw-j_feedback
            delay = np.clip(delays.normal(.02715, .0053), .017, .041)
            age = s[0]-stamp+delay
            pos = last[1:3]
            # 50 Hz body-frame wheel feedback, independent of map/ground-truth pose.
            # Encoder model uses 1.5% scale bias and 12 mm/s Gaussian noise.
            wheel = 1.015*np.array(rotate(*h[-5, 4:6], -h[-5, 3]))+enc_rng.normal(0., .012, 2)
            if mode in ('gate', 'guard', 'input_gate', 'relock') and delivered:
                pos = gate.update(stamp, pos+prior.offset, wheel, base_est)
            held_frames = held_frames+1 if gate.locked else 0
            if mode in ('guard', 'relock') and held_frames >= 11:
                halted = True
            quiet = halted and delivered and np.linalg.norm(wheel) < .045 and abs(h[-5, 6]) < .05
            still = still+1 if quiet else 0
            if not quiet:
                prior.proposals.clear()
            if mode == 'relock' and still >= 5 and prior.confirm(scan[1], pos, yaw, last[1:3]):
                gate.locked = halted = False
                gate.good = held_frames = still = 0
                fix_times.append(round(t, 3))
            err = pos-truth
            jump = np.linalg.norm(err-error) if error is not None and delivered else 0.
            if delivered:
                error = err
            dist = np.linalg.norm(target-pos)
            angle = np.arctan2(*(target-pos)[::-1])-np.pi/2
            desired = np.arctan2(*(target-s[1:3])[::-1])-np.pi/2
            # Approximate encoder velocity measurement with delayed samples.
            speed = h[-5, 4:6]
            w = h[-5, 6]
            i = np.argmin(np.linalg.norm(world.path-pos, axis=1))
            path = world.path[i:i+98]
            v = np.zeros(2)
            solve = 0.
            if not halted and dist > .13 and len(path) > 2 and age <= .125:
                if k % 2 == 0 or prev is None:
                    prev = (pos.copy(), world.grid(pos))
                start = time.monotonic()
                v = planner.step(np.r_[pos, speed, prev[0]], path, prev[1])
                solve = 1000*(time.monotonic()-start)
                limit = min(.60, max(.17, .95*dist))
                v *= min(1., limit/max(np.linalg.norm(v), 1e-9))
            # Body-frame command is held for one controller period. Its mean
            # world heading changes during the command and feedback delay.
            spin = 5. if case == 'spin' and dist > .13 else 0.
            lag = int(round((delay+.050)/.005))
            relative = np.array(rotate(*v, -base_est))
            prediction = w*(lag*.005+.025) if mode in ('phase', 'phase_gain') else 0.
            relative = np.array(rotate(*relative, -prediction))
            gain = 7. if mode in ('gain', 'phase_gain', 'cost8_gain') else 4.
            rate = -w + np.clip(gain*wrap(angle-yaw), -1.6, 1.6)
            if halted or age > .125 or dist <= .13:
                rate = -w
                spin = 0.
            queue[lag:] = [*relative, spin, rate]
            clearance = min(world.distance(states[:, 1], states[:, 2]))-RADIUS
            xy = np.vstack((states[:, 1:3], pos))
            margin = min(np.min(xy-GLOBAL[:2]), np.min(GLOBAL[2:]-xy))-RADIUS
            rows.append([t, *s[1:3], np.linalg.norm(s[4:6]), s[6], wrap(s[3]+s[7]),
                         stamp, x, y, yaw, np.linalg.norm(err), jump,
                         abs(np.degrees(wrap(yaw-joint-base))),
                         abs(np.degrees(wrap(desired-s[3]-s[7]))), clearance, margin,
                         age, *counts, int(p is None), int(delivered), solve, cov,
                         np.linalg.norm(target-s[1:3]), abs(np.degrees(wrap(base_est-base))),
                         np.linalg.norm(last[1:3]-truth), int(gate.locked), *pos, gate.innovation, int(halted)])
            settled = dist <= .13 and np.linalg.norm(s[4:6]) < .03 and abs(s[6]) < .05
            stopped = stopped+1 if settled else 0
            timeout = 14. if case in ('plane', 'blocked') else 11.
            if t >= timeout or stopped >= 8 or clearance <= 0 or margin <= 0:
                break
        else:
            raise RuntimeError('Incomplete run: bag did not contain enough scan patterns')
    np.savetxt(out/'trace.csv', rows, delimiter=',', header=','.join(FIELDS), comments='', fmt='%.8f')
    result = score(rows)
    result['fix_times'] = fix_times
    (out/'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(out.name, json.dumps(result), flush=True)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('case', choices=CASES)
    ap.add_argument('mode', choices=['base', 'dense', 'lever', 'cost', 'phase', 'gain', 'gate', 'input', 'weight', 'voxel',
                                      'phase_gain', 'input_gate', 'input_lever', 'guard', 'relock', 'cost8', 'cost8_gain'])
    ap.add_argument('seed', type=int)
    args = ap.parse_args()
    if os.getenv('IGN_IP') != '127.0.0.1' or not os.getenv('IGN_PARTITION', '').startswith('wall_lab'):
        raise SystemExit('Use the loopback simulation launcher')
    run(args.case, args.mode, args.seed, Path(os.environ['WALL_RESULTS']).resolve(),
        Path(os.environ['WALL_LIO']).resolve(), Path(os.environ['WALL_BAG']).resolve())
