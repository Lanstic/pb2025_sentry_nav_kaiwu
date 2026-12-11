"""Compare polyline and tangent-continuous corner geometry in the offline LiDAR fixture."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from lidar_mount_closed_loop import (
    BARE_YAW_INERTIA, PREVIEW_SETTINGS, Route, fixture_inertia, settling_time, simulate, wrap,
)
from lidar_mount_loopback import scenario


class Segment:
    def __init__(self, start, heading, length, curvature=0.):
        self.start = start
        self.heading = heading
        self.length = length
        self.curvature = curvature
        self.direction = np.array([math.cos(heading), math.sin(heading)])
        self.end, self.end_heading = self.sample(length)

    def sample(self, distance):
        if not self.curvature:
            return self.start + distance * self.direction, self.heading
        heading = self.heading + distance * self.curvature
        displacement = np.array([math.sin(heading) - self.direction[1], self.direction[0] - math.cos(heading)])
        return self.start + displacement / self.curvature, heading

    def project(self, position):
        if self.curvature:
            center = self.start + np.array([-self.direction[1], self.direction[0]]) / self.curvature
            radial = position - center
            heading = math.atan2(radial[1], radial[0]) + math.copysign(math.pi / 2, self.curvature)
            distance = wrap(heading - self.heading) / self.curvature
            if not 0 <= distance <= self.length:
                distance = 0. if math.dist(position, self.start) <= math.dist(position, self.end) else self.length
        else:
            distance = min(self.length, max(0., float((position - self.start) @ self.direction)))
        nearest, _ = self.sample(distance)
        return distance, math.dist(position, nearest)


def turning_vertices(original):
    directions = np.arctan2(original.edges[:, 1], original.edges[:, 0])
    changes = np.array([wrap(angle) for angle in np.diff(directions)])
    breaks = np.flatnonzero(np.abs(changes) > 1e-6) + 1
    return original.points[np.r_[0, breaks, len(original.points)-1]]


class RoundedRoute:
    def __init__(self, original, radius, last_radius=None):
        self.vertices = turning_vertices(original)
        edges = np.diff(self.vertices, axis=0)
        lengths = np.linalg.norm(edges, axis=1)
        headings = np.arctan2(edges[:, 1], edges[:, 0])
        turns = np.array([wrap(angle) for angle in np.diff(headings)])
        if np.any(np.abs(turns) >= math.pi - 1e-6):
            raise ValueError('A reversing path vertex has no tangent circular fillet')
        radii = np.full(len(turns), radius, dtype=float)
        if last_radius is not None and len(radii):
            radii[-1] = last_radius
        trims = np.r_[0., radii * np.tan(np.abs(turns) / 2), 0.]
        needed = trims[:-1] + trims[1:]
        with_turn = needed > 0.
        if np.any(with_turn):
            scale = min(1., float(np.min(.95 * lengths[with_turn] / needed[with_turn])))
            radius *= scale
            radii *= scale
            trims *= scale
        self.radius = radius
        self.corner_radii = radii
        self.points = self.vertices[[0, -1]]
        self.segments = []
        for i, (edge, length, heading) in enumerate(zip(edges, lengths, headings)):
            direction = edge / length
            begin = self.vertices[i] + direction * trims[i]
            line = Segment(begin, heading, length - trims[i] - trims[i+1])
            self.segments.append(line)
            if i < len(turns):
                turn = turns[i]
                self.segments.append(Segment(line.end, heading, radii[i] * abs(turn), math.copysign(1 / radii[i], turn)))
        self.stations = np.r_[0., np.cumsum([segment.length for segment in self.segments])]
        for current, following in zip(self.segments, self.segments[1:]):
            if math.dist(current.end, following.start) > 1e-8 or abs(wrap(current.end_heading - following.heading)) > 1e-8:
                raise ValueError('Fillet joins must match in position and tangent')

    def sample(self, station):
        station = min(self.stations[-1], max(0., station))
        index = min(len(self.segments)-1, int(np.searchsorted(self.stations, station, side='right'))-1)
        return self.segments[index].sample(station - self.stations[index])

    def project(self, position):
        station = nearest = math.inf
        for segment, start in zip(self.segments, self.stations):
            distance, error = segment.project(position)
            if error < nearest:
                station, nearest = start + distance, error
        return station, nearest


def measure(path, original, last_corner, stats, samples):
    error = np.degrees(np.abs(samples[:, 1]))
    station, _ = path.project(last_corner)
    event = int(np.searchsorted(samples[:, 11], station - 1e-9))
    projections = [original.project(position) for position in samples[:, 9:11]]
    raw_heading = [original.sample(station)[1] for station, _ in projections]
    raw_error = samples[:, 1] + samples[:, 7] - raw_heading
    raw_error = np.degrees(np.abs(np.arctan2(np.sin(raw_error), np.cos(raw_error))))
    return {
        'spin_rad_s': stats['spin_rad_s'], 'delay_s': stats['feedback_delay_s'],
        'peak_active_tangent_deg': stats['error_peak_deg'],
        'peak_original_tangent_deg': float(raw_error[samples[:, 0] >= 1.].max()),
        'last_corner_time_s': float(samples[event, 0]),
        'recovery_s': settling_time(error, event),
        'peak_own_path_deviation_m': stats['cross_track_peak_m'],
        'peak_original_path_deviation_m': float(max(distance for _, distance in projections)),
        'target_error_m': stats['target_error_m'], 'reached': stats['reached'],
    }


def run_trial(path, original, last_corner, spin, delay):
    stats, rows = simulate('corner', spin, delay=delay, start_at_spin=True, path=path,
                           yaw_inertia_ratio=fixture_inertia(1.5, 0.) / BARE_YAW_INERTIA,
                           **PREVIEW_SETTINGS)
    if not stats['reached'] or not np.all(rows[:, 4] == spin):
        raise ValueError('Path comparison requires complete runs at the prescribed spin')
    return measure(path, original, last_corner, stats, rows), rows


def worst(trial, metric):
    return max(math.inf if run[metric] is None else run[metric] for run in trial['runs'])


def plot_radius_study(trials, selected, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    panels = [('peak_active_tangent_deg', 'Peak angle error (°)', 1.),
              ('recovery_s', 'Last-corner recovery (s)', 1.),
              ('peak_original_path_deviation_m', 'Deviation from original (cm)', 100.)]
    fig, axes = plt.subplots(1, len(panels), figsize=(11, 4.1))
    fig.subplots_adjust(left=.08, right=.98, bottom=.18, top=.76, wspace=.42)
    fig.suptitle('Centered 1.5 kg fixture at 80 ms feedback delay', y=.98)
    for axis, (metric, label, unit) in zip(axes, panels):
        for is_uniform, color, series_label in [
            (True, '#59626a', 'Uniform radius'), (False, '#1168a2', 'Only final radius varies'),
        ]:
            series = [t for t in trials if t['uniform'] == is_uniform]
            axis.plot([t['last_radius_m'] for t in series], [unit * worst(t, metric) for t in series],
                      '.-', color=color, label=series_label)
        axis.scatter(selected['last_radius_m'], unit * worst(selected, metric), s=36, color='#b34929',
                     zorder=4, label='Selected geometry')
        axis.set(xlabel='Final radius (m)', ylabel=label)
        axis.grid(alpha=.22)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(.52, .90), ncol=3, frameon=False)
    fig.savefig(output, dpi=175)
    plt.close(fig)


def run_radius_study(original, output_dir):
    radius_pairs = [(0., 0.)] + [(r, r) for r in (.06, .07, .08, .09, .10, .11, .12, .125, .15, .20, .25, .27, .28)]
    radius_pairs += [(.25, r) for r in (.06, .08, .10, .12, .15)]
    paths = [original if radius == 0. else RoundedRoute(original, radius, last) for radius, last in radius_pairs]
    last_corner = paths[-1].vertices[-2]
    trials = []
    previous_geometries = set()
    for (radius, last), path in zip(radius_pairs, paths):
        actual = tuple(path.corner_radii) if radius else (0.,)
        if actual in previous_geometries:
            raise ValueError('Two requested radius settings produced the same geometry')
        previous_geometries.add(actual)
        trials.append({'radius_m': actual[0], 'last_radius_m': actual[-1], 'uniform': radius == last,
                       'runs': [run_trial(path, original, last_corner, spin, .08)[0] for spin in (-.50, .50)]})

    max_recovery = worst(trials[0], 'recovery_s')
    selected = min((trial for trial in trials if worst(trial, 'recovery_s') <= max_recovery),
                   key=lambda trial: worst(trial, 'peak_active_tangent_deg'))
    nominal = []
    for path, trial in zip(paths, trials):
        if trial is selected or (trial['uniform'] and trial['radius_m'] in (0., .25)):
            nominal.append({**trial, 'runs': [run_trial(path, original, last_corner, spin, .02)[0]
                                              for spin in (-.50, .50)]})
    summary = {'loaded_mass_kg': 1.5, 'worst_recovery_limit_s': max_recovery, 'selected': selected,
               'trials_80ms': trials, 'validation_20ms': nominal}
    (output_dir / 'rounded_corner_radius_study.json').write_text(json.dumps(summary, indent=2) + '\n')
    plot_radius_study(trials, selected, output_dir / 'rounded_corner_radius_study.png')


def plot(original, rounded, last_corner, results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(10.8, 4.3), constrained_layout=True)
    fig.suptitle('Independent 1.5 kg LiDAR fixture — rounded corner comparison')
    xy, error = axes
    curve = np.array([rounded.sample(station)[0] for station in np.linspace(0., rounded.stations[-1], 900)])
    xy.plot(original.points[:, 0], original.points[:, 1], '--', color='#59626a', lw=1.3, label='Original plan')
    xy.plot(curve[:, 0], curve[:, 1], '-', color='#1168a2', lw=1.7, label='Rounded plan')
    xy.set(xlim=(last_corner[0]-.33, last_corner[0]+.27), ylim=(last_corner[1]-.23, last_corner[1]+.16),
           aspect='equal', title='Last corner', xlabel='X (m)', ylabel='Y (m)')
    for name, color, style in [('original', '#59626a', '--'), ('rounded', '#1168a2', '-')]:
        _, rows = results[(.50, .02, name)]
        xy.plot(rows[:, 9], rows[:, 10], ls=':', color=color, lw=1.5, label=f'{name.capitalize()} chassis trace')
        error.plot(rows[:, 0], np.degrees(rows[:, 1]), color=color, ls=style, lw=1.5, label=f'{name.capitalize()} path')
    error.axhspan(-5, 5, color='#e8f3ed', zorder=0)
    error.set(title='+0.50 rad/s, 20 ms feedback delay', xlabel='Time (s)', ylabel='Error to active tangent (°)')
    for axis in axes:
        axis.grid(alpha=.22)
        axis.legend(frameon=False, fontsize=8.3)
    fig.savefig(output, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    parser.add_argument('--radius-study', action='store_true', help='Compare uniform and final-only radii at 80 ms')
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    original = Route(scenario('corner')[3][0])
    if args.radius_study:
        run_radius_study(original, args.output_dir)
        return
    rounded = RoundedRoute(original, radius=.25)
    last_corner = rounded.vertices[-2]
    point_samples = [rounded.sample(station)[0] for station in np.linspace(0., rounded.stations[-1], 1201)]
    geometry_error = max(original.project(point)[1] for point in point_samples)

    results = {}
    for delay in (.02, .08):
        for spin in (-.50, .50):
            for name, path in [('original', original), ('rounded', rounded)]:
                results[(spin, delay, name)] = run_trial(path, original, last_corner, spin, delay)
    summary = {
        'loaded_mass_kg': 1.5, 'assumed_yaw_inertia_kg_m2': fixture_inertia(1.5, 0.),
        'fillet_count': len(rounded.vertices)-2, 'fillet_radius_m': rounded.radius,
        'original_length_m': original.stations[-1], 'rounded_length_m': rounded.stations[-1],
        'rounded_plan_max_distance_from_original_m': geometry_error,
        'cases': [{'path': name, **stats} for (_, _, name), (stats, _) in results.items()],
    }
    (args.output_dir / 'rounded_corner_results.json').write_text(json.dumps(summary, indent=2) + '\n')
    plot(original, rounded, last_corner, results, args.output_dir / 'rounded_corner_comparison.png')


if __name__ == '__main__':
    main()
