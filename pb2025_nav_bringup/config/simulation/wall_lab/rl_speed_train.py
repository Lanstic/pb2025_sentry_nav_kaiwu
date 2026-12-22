#!/usr/bin/env python3
"""Offline tabular Q-learning for discrete speed-level selection.

This is a lightweight path-following surrogate built from the same world
geometry, prebuilt static maps and discrete action set as full_chain_lab.
It is intended for fast local experimentation; candidate policies are still
validated in the full ROS/Gazebo closed loop before any vehicle use.
"""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import sys
import tempfile

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT / 'tools'))
from context_speed_limiter import (  # noqa: E402
    LEVELS, POLICY_BINS, SpeedFeatures, SpeedLimiterCore, build_clearance_grid,
    corridor_obstacle_from_points, lateral_obstacle_from_points, path_curvature,
    policy_state_key, quantize_level, sample_clearance, SpeedPolicy,
)
from scene import RADIUS, World  # noqa: E402

DT = 0.1
MAX_TIME = 25.0
ACCEL = 4.5
DECEL = 4.5
DEFAULT_OBSTACLE_CORRIDOR_HALF = 0.30
LOOKAHEAD = 1.2


def read_pgm_map(yaml_path):
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    data = (yaml_path.parent / meta['image']).read_bytes()
    index = 0
    fields = []
    while len(fields) < 4:
        while data[index:index + 1].isspace():
            index += 1
        end = index
        while end < len(data) and not data[end:end + 1].isspace():
            end += 1
        fields.append(data[index:end])
        index = end
    index += 1
    _, width, height, _ = fields
    width, height = int(width), int(height)
    image = np.frombuffer(data[index:index + width * height],
                          dtype=np.uint8).reshape(height, width)
    # map_server: image row 0 is top; OccupancyGrid row 0 is bottom.
    grid = np.flipud(image)
    occupancy = np.where(grid < 100, 100, np.where(grid > 220, 0, -1)).astype(np.int8)
    return occupancy, float(meta['resolution']), (
        float(meta['origin'][0]), float(meta['origin'][1]))


def path_data(path, goal_distance):
    pts = np.asarray(path, dtype=float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    cum = np.r_[0.0, np.cumsum(seg)]
    total = min(float(goal_distance), float(cum[-1]))
    return pts, cum, total


def path_pose(pts, cum, total, s):
    s = max(0.0, min(total, float(s)))
    x = float(np.interp(s, cum, pts[:, 0]))
    y = float(np.interp(s, cum, pts[:, 1]))
    lo = max(0.0, s - 0.15)
    hi = min(total, s + 0.15)
    if hi - lo < 1e-6:
        hi = min(total, s + 0.15)
        lo = max(0.0, hi - 0.15)
    ax = float(np.interp(lo, cum, pts[:, 0]))
    ay = float(np.interp(lo, cum, pts[:, 1]))
    bx = float(np.interp(hi, cum, pts[:, 0]))
    by = float(np.interp(hi, cum, pts[:, 1]))
    tx, ty = bx - ax, by - ay
    norm = math.hypot(tx, ty)
    if norm < 1e-9:
        tx, ty = 1.0, 0.0
    else:
        tx, ty = tx / norm, ty / norm
    return (x, y), (tx, ty)


def ahead_points(pts, cum, total, s, distance=LOOKAHEAD, spacing=0.2):
    out = []
    k = 0
    while k * spacing <= distance + 1e-9:
        pos, _ = path_pose(pts, cum, total, min(total, s + k * spacing))
        out.append(pos)
        k += 1
    return out


def dynamic_spec(name, speed=0.5, start=0.0):
    if name == 'none':
        return None
    speed = max(0.05, float(speed))
    start = max(0.0, float(start))
    size = (0.6, 0.6, 0.9)
    if name == 'crossing':
        half = 3.0 * speed
        waypoints = [(0.0, -2.0, -half), (start, -2.0, -half),
                     (start + (half + 6.0) / speed, -2.0, 6.0)]
    elif name == 'headon':
        waypoints = [(0.0, -4.0, 0.0), (start, -4.0, 0.0),
                     (start + 4.0 / speed, 0.0, 0.0)]
    else:
        move_end = start + 1.5
        x_end = -2.2 - 1.5 * speed
        waypoints = [(0.0, -2.2, 0.0), (start, -2.2, 0.0),
                     (move_end, x_end, 0.0), (move_end + 1000.0, x_end, 0.0)]
    return {'waypoints': waypoints, 'size': size}


class SpeedEnv:
    def __init__(self, scenario, levels=LEVELS, rng=None, obstacle_corridor_half=None):
        self.scenario = scenario
        self.levels = tuple(float(v) for v in levels)
        self.obstacle_corridor_half = float(
            DEFAULT_OBSTACLE_CORRIDOR_HALF if obstacle_corridor_half is None
            else obstacle_corridor_half)
        self.rng = rng or np.random.default_rng(42)
        with tempfile.TemporaryDirectory() as tmp:
            self.world = World(scenario['scene'], Path(tmp) / 'w.sdf',
                               dynamic=dynamic_spec(scenario.get('dynamic', 'none')))
        self.pts, self.cum, self.total = path_data(self.world.path, scenario['goal'])
        occ, res, origin = read_pgm_map(HERE / scenario['map'])
        self.clearance_grid = build_clearance_grid(occ, res)
        self.res = res
        self.origin = origin
        self._precompute_features()
        self.reset()

    def _precompute_features(self):
        self.ds = 0.05
        self.count = int(math.ceil(self.total / self.ds)) + 1
        self.f_xy = np.zeros((self.count, 2))
        self.f_tangent = np.zeros((self.count, 2))
        self.f_clearance = np.zeros(self.count)
        self.f_curvature = np.zeros(self.count)
        for i in range(self.count):
            s = min(self.total, i * self.ds)
            (x, y), tangent = path_pose(self.pts, self.cum, self.total, s)
            self.f_xy[i] = (x, y)
            self.f_tangent[i] = tangent
            clearance = sample_clearance(
                self.clearance_grid, self.res, self.origin, x, y)
            pts_ahead = ahead_points(self.pts, self.cum, self.total, s)
            for px, py in pts_ahead:
                clearance = min(clearance, sample_clearance(
                    self.clearance_grid, self.res, self.origin, px, py))
            self.f_clearance[i] = clearance
            self.f_curvature[i] = (
                path_curvature(pts_ahead, LOOKAHEAD) if len(pts_ahead) >= 3 else 0.0)

    def _cache_index(self):
        return max(0, min(self.count - 1, int(round(self.s / self.ds))))

    def reset(self):
        self.s = 0.0
        self.v = 0.0
        self.t = 0.0
        self.prev_action = None
        self.delay = [0.0]
        self.done = False
        self.success = False
        self.collision = False
        self.min_clearance = float('inf')
        self.min_dynamic_clearance = float('inf')
        return self.features()

    def features(self):
        idx = self._cache_index()
        x, y = self.f_xy[idx]
        tangent = self.f_tangent[idx]
        clearance = float(self.f_clearance[idx])
        curvature = float(self.f_curvature[idx])
        obstacle = float('inf')
        obstacle_lateral = float('inf')
        if self.world.dynamic is not None:
            box = self.world.dynamic_box(self.t)
            if box is not None:
                a, b, c, d, _ = box
                perimeter = []
                for yy in np.linspace(b, d, 5):
                    perimeter += [(xx, yy) for xx in np.linspace(a, c, 5)]
                obstacle = corridor_obstacle_from_points(
                    perimeter, (x, y), tangent, self.obstacle_corridor_half)
                obstacle_lateral = lateral_obstacle_from_points(
                    perimeter, (x, y), tangent, max_forward=3.0)
        return SpeedFeatures(
            clearance=clearance, obstacle_distance=obstacle,
            curvature=curvature, recovery=False, valid=True, speed=self.v,
            goal_distance=max(0.0, self.total - self.s),
            obstacle_lateral=obstacle_lateral)

    def step(self, action):
        if isinstance(action, (int, np.integer)):
            action_index = int(action)
            target = float(self.levels[action_index])
        else:
            target = float(np.clip(float(action), 0.0,
                                   float(self.levels[-1])))
            action_index = int(np.argmin(
                np.abs(np.asarray(self.levels) - target)))
        self.delay.append(target)
        delayed = self.delay.pop(0)
        delta = max(-DECEL * DT, min(ACCEL * DT, delayed - self.v))
        self.v = max(0.0, self.v + delta)
        self.s += self.v * DT
        self.t += DT
        idx = self._cache_index()
        x, y = self.f_xy[idx]
        static_clear = float(self.world.distance(x, y) - RADIUS)
        dynamic_clear = float('inf')
        if self.world.dynamic is not None:
            dynamic_clear = float(
                self.world.dynamic_distance(x, y, self.t) - RADIUS)
        self.min_clearance = min(self.min_clearance, static_clear)
        self.min_dynamic_clearance = min(self.min_dynamic_clearance, dynamic_clear)
        self.collision = bool(static_clear < 0.0 or dynamic_clear < 0.0)
        self.success = bool(not self.collision and self.s >= self.total - 1e-3)
        done = bool(self.collision or self.success or self.t >= MAX_TIME)
        progress = min(self.v * DT, max(0.0, self.total - (self.s - self.v * DT)))
        reward = progress * 2.0 - 0.02
        if self.world.dynamic is not None and dynamic_clear < 0.10:
            reward -= 1.5
        if self.prev_action is not None:
            reward -= 0.002 * abs(int(action_index) - int(self.prev_action))
        self.prev_action = int(action_index)
        if self.collision:
            reward -= 100.0
        if self.success:
            reward += 10.0
        self.done = done
        info = dict(success=self.success, collision=self.collision,
                    time=self.t, speed_max=self.v,
                    min_clearance=self.min_clearance,
                    min_dynamic_clearance=self.min_dynamic_clearance,
                    progress=self.s / max(self.total, 1e-6))
        return self.features(), float(reward), done, info


def recovery_distance_by_level(levels, base_distance, reference_speed, min_scale):
    """Couple each trained speed level to an inverse-speed escape distance.

    At or below the reference speed the base distance is kept; above it the
    distance shrinks inversely with speed so higher-speed policies do not
    overshoot during recovery. The result is stored in the policy artifact and
    published by context_speed_limiter for BackUpFreeSpace to apply.
    """
    base = max(0.0, float(base_distance))
    ref = max(0.05, float(reference_speed))
    floor = max(0.05, min(1.0, float(min_scale)))
    out = {}
    for level in levels:
        speed = float(level)
        scale = min(1.0, ref / max(speed, ref))
        scale = max(floor, scale)
        out[f'{speed:.3f}'] = round(base * scale, 6)
    return out


def make_scenarios():
    return [
        dict(name='open', scene='open', map='open_map.yaml', goal=3.5, dynamic='none'),
        dict(name='corner', scene='chain_outer', map='chain_outer_map.yaml',
             goal=2.4, dynamic='none'),
        dict(name='dyn_cross', scene='open', map='open_map.yaml', goal=3.5,
             dynamic='crossing'),
    ]


def rule_level(feature, levels):
    core = SpeedLimiterCore(
        levels=tuple(levels), open_clearance=0.6, narrow_clearance=0.42,
        narrow_min_speed=0.30, obstacle_stop=0.9, obstacle_margin=0.4,
        obstacle_decel=3.0, lat_accel=2.5, recovery_level=0.5)
    caps = {
        'clearance': core._clearance_cap(float(feature.clearance)),
        'obstacle': core._obstacle_cap(float(feature.obstacle_distance)),
        'curve': core._curve_cap(float(feature.curvature)),
        'recovery': core.recovery_level,
    }
    return quantize_level(min(caps.values()), levels)


def evaluate_policy(policy, scenarios, levels=LEVELS, obstacle_corridor_half=None):
    metrics = {}
    for scenario in scenarios:
        env = SpeedEnv(scenario, levels=levels,
                       obstacle_corridor_half=obstacle_corridor_half)
        feature = env.reset()
        info = {}
        for _ in range(int(MAX_TIME / DT) + 5):
            key = policy_state_key(feature)
            level = policy.get(key)
            if level is None:
                level = rule_level(feature, levels)
            action = int(np.argmin(np.abs(np.asarray(levels) - float(level))))
            feature, _, done, info = env.step(action)
            if done:
                break
        metrics[scenario['name']] = info
    return metrics


def evaluate_continuous_policy(q_values, scenarios, levels, temperature=0.1,
                               obstacle_corridor_half=None, jerk_limit=0.0):
    """Use the same Q lookup, safety envelope and jerk dynamics as the node."""
    policy = SpeedPolicy({'q_values': q_values}, levels, True, temperature)
    metrics = {}
    for scenario in scenarios:
        env = SpeedEnv(scenario, levels=levels,
                       obstacle_corridor_half=obstacle_corridor_half)
        core = SpeedLimiterCore(
            levels=tuple(levels), continuous=True, jerk_limit=jerk_limit,
            accel_rate=4.0, decel_rate=4.0, open_clearance=0.6,
            narrow_clearance=0.42, narrow_min_speed=0.30, obstacle_stop=0.9,
            obstacle_margin=0.4, obstacle_decel=3.0, lat_accel=2.5, recovery_level=0.5)
        feature = env.reset()
        info = {}
        for _ in range(int(MAX_TIME / DT) + 5):
            _, target, _ = policy.lookup(policy_state_key(feature))
            decision = core.step(env.t, feature, policy_target=target)
            feature, _, done, info = env.step(float(decision['output_limit']))
            if done:
                break
        metrics[scenario['name']] = info
    return metrics


def policy_score(metrics):
    score = 0.0
    for result in metrics.values():
        if result.get('collision') or not result.get('success'):
            score -= 1000.0
        score -= float(result.get('time', MAX_TIME))
        if result.get('min_dynamic_clearance', 99) < 0.10:
            score -= 500.0
    return score


def train_one(seed, scenarios, args, levels=LEVELS, obstacle_corridor_half=None):
    levels = tuple(float(v) for v in levels)
    rng = np.random.default_rng(seed)
    actions = len(levels)
    q = defaultdict(lambda: np.zeros(actions))
    envs = [SpeedEnv(s, levels=levels, rng=rng,
                     obstacle_corridor_half=obstacle_corridor_half)
            for s in scenarios]
    best_policy = {}
    best_q = {}
    best_result = {}
    best_score = -float('inf')
    best_episode = 0
    for episode in range(args.episodes):
        idx = episode % len(envs)
        env = envs[idx]
        feature = env.reset()
        key = policy_state_key(feature)
        eps = max(0.01, args.epsilon * (1.0 - episode / max(1, args.episodes)))
        alpha = max(0.02, args.alpha * (1.0 - 0.5 * episode / max(1, args.episodes)))
        done = False
        while not done:
            if rng.random() < eps:
                action = int(rng.integers(actions))
            else:
                action = int(np.argmax(q[key]))
            next_feature, reward, done, _ = env.step(action)
            next_key = policy_state_key(next_feature)
            target = reward
            if not done:
                target += args.gamma * float(np.max(q[next_key]))
            q[key][action] += alpha * (target - q[key][action])
            key = next_key
        if (episode + 1) % args.eval_every == 0:
            policy = {k: float(levels[int(np.argmax(v))]) for k, v in q.items()}
            result = evaluate_policy(policy, scenarios, levels=levels,
                                     obstacle_corridor_half=obstacle_corridor_half)
            score = policy_score(result)
            if score > best_score:
                best_score = score
                best_policy = policy
                best_q = {k: [float(x) for x in v] for k, v in q.items()}
                best_result = result
                best_episode = episode + 1
            if (episode + 1) % (args.eval_every * 4) == 0:
                print(json.dumps({
                    'seed': seed, 'episode': episode + 1, 'score': score,
                    'best_score': best_score, 'best_episode': best_episode,
                    'states': len(policy), 'eval': result}), flush=True)
    policy = best_policy or {k: float(levels[int(np.argmax(v))]) for k, v in q.items()}
    if not best_q:
        best_q = {k: [float(x) for x in v] for k, v in q.items()}
    result = best_result or evaluate_policy(
        policy, scenarios, levels=levels,
        obstacle_corridor_half=obstacle_corridor_half)
    return {
        'seed': seed, 'policy': policy, 'q_values': best_q, 'eval': result,
        'best_episode': best_episode, 'best_score': best_score,
        'states': len(policy),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--episodes', type=int, default=20000)
    parser.add_argument('--seeds', default='42,43,44')
    parser.add_argument('--epsilon', type=float, default=0.35)
    parser.add_argument('--alpha', type=float, default=0.15)
    parser.add_argument('--gamma', type=float, default=0.95)
    parser.add_argument('--eval-every', type=int, default=500)
    parser.add_argument('--max-speed', type=float, default=2.0,
                        help='highest speed level to include (m/s)')
    parser.add_argument('--levels', default='',
                        help='explicit comma-separated levels; overrides --max-speed')
    parser.add_argument('--obstacle-corridor-half', type=float,
                        default=DEFAULT_OBSTACLE_CORRIDOR_HALF,
                        help='path corridor half-width for obstacle features (m)')
    parser.add_argument('--recovery-distance-base', type=float, default=0.5,
                        help='base recovery/backup distance at reference speed (m)')
    parser.add_argument('--recovery-reference-speed', type=float, default=1.5,
                        help='speed at or below which the base recovery distance is kept')
    parser.add_argument('--recovery-min-scale', type=float, default=0.25,
                        help='minimum recovery-distance scale at very high speed')
    args = parser.parse_args()
    if args.levels.strip():
        levels = tuple(sorted({float(x) for x in args.levels.split(',')}))
    else:
        if not 0.0 < args.max_speed <= float(LEVELS[-1]):
            raise SystemExit('max-speed must be in (0, %.2f]' % LEVELS[-1])
        levels = tuple(v for v in LEVELS if v < args.max_speed - 1e-9)
        levels = levels + (float(args.max_speed),)
    if len(levels) < 2 or levels[0] < 0.0 or levels[-1] <= 0.0:
        raise SystemExit('invalid speed levels')
    scenarios = make_scenarios()
    seeds = [int(s) for s in args.seeds.split(',') if s.strip()]
    runs = []
    for seed in seeds:
        run = train_one(seed, scenarios, args, levels=levels,
                        obstacle_corridor_half=args.obstacle_corridor_half)
        runs.append(run)
        print(json.dumps({
            'seed': seed, 'best_score': run['best_score'],
            'best_episode': run['best_episode'], 'states': run['states'],
            'eval': run['eval']}), flush=True)
    best = max(runs, key=lambda r: r['best_score'])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({
        'levels': list(levels),
        'bins': POLICY_BINS,
        'policy': best['policy'],
        'q_values': best['q_values'],
        'eval': best['eval'],
        'best_seed': best['seed'],
        'best_episode': best['best_episode'],
        'best_score': best['best_score'],
        'seeds': {
            str(run['seed']): {
                'best_score': run['best_score'],
                'best_episode': run['best_episode'],
                'states': run['states'],
                'eval': run['eval'],
                'policy': run['policy'],
                'q_values': run['q_values'],
            } for run in runs
        },
        'recovery': {
            'base_distance': float(args.recovery_distance_base),
            'reference_speed': float(args.recovery_reference_speed),
            'min_scale': float(args.recovery_min_scale),
            'by_level': recovery_distance_by_level(
                levels, args.recovery_distance_base,
                args.recovery_reference_speed, args.recovery_min_scale),
        },
        'training': {
            'episodes': args.episodes, 'seeds': seeds,
            'alpha': args.alpha, 'gamma': args.gamma,
            'epsilon': args.epsilon,
            'max_speed': levels[-1],
            'obstacle_corridor_half': args.obstacle_corridor_half,
            'recovery_distance_base': float(args.recovery_distance_base),
            'recovery_reference_speed': float(args.recovery_reference_speed),
            'recovery_min_scale': float(args.recovery_min_scale),
            'rule_open_clearance': 0.6, 'rule_narrow_clearance': 0.42,
            'rule_narrow_min_speed': 0.30,
        },
    }, indent=2, sort_keys=True) + '\n')
    print(json.dumps({
        'out': str(args.out), 'best_seed': best['seed'],
        'best_episode': best['best_episode'], 'best_score': best['best_score'],
        'states': len(best['policy']), 'eval': best['eval'],
        'seed_scores': {run['seed']: run['best_score'] for run in runs},
    }, indent=2), flush=True)


if __name__ == '__main__':
    main()
