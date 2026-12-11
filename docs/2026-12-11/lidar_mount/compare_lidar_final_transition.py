"""Test last-corner waypoint placement and curvature continuity in the offline LiDAR fixture."""

import argparse
import itertools
import json
import math
from pathlib import Path

import numpy as np

from compare_lidar_rounded_corners import RoundedRoute, Route, Segment, run_trial, scenario, wrap


class QuinticBlend:
    def __init__(self, start, corner, end, exit_anchor=None):
        self.start, self.end = start, end
        if exit_anchor is None:
            exit_anchor = corner
        # Collinear first and last control-point triples give zero endpoint curvature.
        controls = np.array([start, start + (corner-start)/3, start + 2*(corner-start)/3,
                             end + 2*(exit_anchor-end)/3, end + (exit_anchor-end)/3, end])
        self.coefficients = np.array([math.comb(5, degree) * np.diff(controls, n=degree, axis=0)[0]
                                      for degree in range(6)])
        self.derivative = np.arange(1, 6)[:, None] * self.coefficients[1:]
        self.parameters = np.linspace(0., 1., 513)
        self.lookup = Route(np.polynomial.polynomial.polyval(self.parameters, self.coefficients).T)
        self.length = self.lookup.stations[-1]
        self.heading = self.sample(0.)[1]
        self.end_heading = self.sample(self.length)[1]

    def sample(self, distance):
        t = np.interp(distance, self.lookup.stations, self.parameters)
        point = np.polynomial.polynomial.polyval(t, self.coefficients)
        velocity = np.polynomial.polynomial.polyval(t, self.derivative)
        return point, math.atan2(velocity[1], velocity[0])

    def project(self, position):
        return self.lookup.project(position)


class FinalTransitionRoute(RoundedRoute):
    def __init__(self, baseline, entry_m, exit_m):
        self.vertices = baseline.vertices
        self.points = baseline.points
        corner = self.vertices[-2]
        incoming, _, outgoing = baseline.segments[-3:]
        incoming_length = math.dist(incoming.start, corner) - entry_m
        outgoing_length = math.dist(corner, outgoing.end) - exit_m
        if incoming_length <= 0 or outgoing_length <= 0:
            raise ValueError('Final transition must fit between the surrounding segments')
        entry_line = Segment(incoming.start, incoming.heading, incoming_length)
        exit_line = Segment(corner + exit_m * outgoing.direction, outgoing.heading, outgoing_length)
        blend = QuinticBlend(entry_line.end, corner, exit_line.start)
        if (abs(wrap(blend.heading - entry_line.end_heading)) > 1e-8
                or abs(wrap(blend.end_heading - exit_line.heading)) > 1e-8):
            raise ValueError('Final transition must join both tangents')
        self.segments = [*baseline.segments[:-3], entry_line, blend, exit_line]
        self.stations = np.r_[0., np.cumsum([segment.length for segment in self.segments])]


def evaluate(path, original, corner):
    records, traces = [], []
    for delay, spin in itertools.product((.02, .08), (-.50, .50)):
        stats, rows = run_trial(path, original, corner, spin, delay)
        last_exit = int(np.searchsorted(rows[:, 11], path.stations[-2] - 1e-9))
        stats['final_transition_exit_s'] = float(rows[last_exit, 0])
        stats['settled_at_s'] = (stats['last_corner_time_s'] + stats['recovery_s']
                                 if stats['recovery_s'] is not None else None)
        records.append(stats)
        traces.append(rows)
    return records, traces


def select_path(baseline, candidates):
    def qualifies(candidate):
        for before, after in zip(baseline, candidate['runs']):
            if after['peak_original_path_deviation_m'] > before['peak_original_path_deviation_m'] + .001:
                return False
            if (after['recovery_s'] is None or after['recovery_s'] > before['recovery_s'] + 1e-9
                    or after['peak_active_tangent_deg'] > before['peak_active_tangent_deg'] + 1e-9):
                return False
        run = candidate['runs'][0]
        return (run['recovery_s'] is not None and run['recovery_s'] < baseline[0]['recovery_s']
                and run['settled_at_s'] < baseline[0]['settled_at_s'])

    return min((candidate for candidate in candidates if qualifies(candidate)),
               key=lambda candidate: (candidate['runs'][0]['recovery_s'],
                                      max(run['recovery_s'] for run in candidate['runs'][2:]),
                                      max(run['peak_active_tangent_deg'] for run in candidate['runs'])),
               default=None)


def plot(baseline, traces_before, traces_after, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.1), sharex=True, sharey=True)
    fig.subplots_adjust(left=.09, right=.98, top=.82, bottom=.10, hspace=.38, wspace=.16)
    fig.suptitle('Centered 1.5 kg fixture — final corner recovery', y=.98)
    for axis, stats, before, after in zip(axes.flat, baseline, traces_before, traces_after):
        anchor = stats['last_corner_time_s']
        axis.axhspan(-5, 5, color='#e8f3ed', label='±5°')
        for trace, label, color, style in [(before, 'Circular baseline', '#555b62', '--'),
                                           (after, 'Quintic blend', '#1168a2', '-')]:
            axis.plot(trace[:, 0] - anchor, np.degrees(trace[:, 1]), lw=1.55, color=color, ls=style, label=label)
        axis.axvline(0., color='#777777', lw=1., ls=':')
        axis.grid(alpha=.22)
        axis.set(xlim=(-.45, .65), ylim=(-16, 16),
                 title=f'{int(stats["delay_s"] * 1000)} ms, {stats["spin_rad_s"]:+.2f} rad/s')
    for axis in axes[:, 0]:
        axis.set_ylabel('Signed angle error (°)')
    for axis in axes[-1, :]:
        axis.set_xlabel('Time from baseline last turn (s)')
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', ncol=3, frameon=False, bbox_to_anchor=(.5, .93))
    fig.savefig(output, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    original = Route(scenario('corner')[3][0])
    baseline_path = RoundedRoute(original, .25, .12)
    corner = baseline_path.vertices[-2]
    baseline, traces_before = evaluate(baseline_path, original, corner)
    trials = dict.fromkeys(itertools.chain(
        itertools.product((.025, .040, .055, .070, .085), repeat=2),
        itertools.product((.028, .031, .034, .037), (.034, .041, .048, .055)),
        itertools.product((.030, .031, .032, .033), (.052, .055, .058)),
    ))
    candidates = []
    for entry_m, exit_m in trials:
        path = FinalTransitionRoute(baseline_path, entry_m, exit_m)
        runs, _ = evaluate(path, original, corner)
        candidates.append({'entry_m': entry_m, 'exit_m': exit_m, 'runs': runs})

    chosen = select_path(baseline, candidates)
    if chosen is None:
        raise ValueError('No tested transition met the recovery, peak error and path criteria')
    path = FinalTransitionRoute(baseline_path, chosen['entry_m'], chosen['exit_m'])
    _, traces_after = evaluate(path, original, corner)
    blend = path.segments[-2]
    summary = {'loaded_mass_kg': 1.5, 'baseline': baseline, 'selected': chosen,
               'original_last_vertex_xy_m': corner.tolist(), 'selected_entry_xy_m': blend.start.tolist(),
               'selected_exit_xy_m': blend.end.tolist(), 'candidates': candidates}
    (args.output_dir / 'final_transition_results.json').write_text(json.dumps(summary, indent=2) + '\n')
    plot(baseline, traces_before, traces_after, args.output_dir / 'final_transition_comparison.png')


if __name__ == '__main__':
    main()
