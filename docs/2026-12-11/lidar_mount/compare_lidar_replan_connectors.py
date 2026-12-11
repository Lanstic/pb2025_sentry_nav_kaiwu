"""Offline geometric comparison of 90-degree replans in the independent LiDAR fixture."""

import argparse
import itertools
import json
import math
from functools import partial
from pathlib import Path

import numpy as np

from compare_lidar_final_transition import QuinticBlend
from compare_lidar_whole_path_blends import BlendedRoute, REPLAN_AT, Route, Segment, blend_replan, measure
from lidar_mount_closed_loop import BARE_YAW_INERTIA, PREVIEW_SETTINGS, fixture_inertia, simulate, wrap


def connector(original, incoming, offset_m, advance_m, return_to_goal):
    start, raw_goal = original.points
    outward = original.edges[0] / original.lengths[0]
    new_heading = math.atan2(outward[1], outward[0])
    forward = np.array([math.cos(incoming), math.sin(incoming)])
    if abs(wrap(new_heading-incoming)-math.pi/2) > 1e-8:
        raise ValueError('This benchmark connector requires a 90-degree left replan')

    corner = start + offset_m * forward
    exit_point = corner + advance_m * outward
    turn = QuinticBlend(start, corner, exit_point)
    remaining = original.lengths[0] - advance_m
    if return_to_goal:
        # The return uses the entire remaining length. Its forward progress is linear in the curve parameter.
        handle = .60 * remaining * outward
        suffix = QuinticBlend(exit_point, exit_point + handle, raw_goal, exit_anchor=raw_goal-handle)
        goal = raw_goal
    else:
        suffix = Segment(exit_point, new_heading, remaining)
        goal = suffix.end
    return BlendedRoute(np.array([start, goal]), [turn, suffix])


def evaluate(curve):
    initial = Route([[0., 0.], [3., 0.]])
    cases, traces = [], []
    for delay, spin in itertools.product((.02, .08), (-.50, .50)):
        stats, trace = simulate('replan', spin, delay=delay, start_at_spin=True, replan_geometry=curve,
                                yaw_inertia_ratio=fixture_inertia(1.5, 0.) / BARE_YAW_INERTIA, **PREVIEW_SETTINGS)
        if not stats['reached'] or not np.all(trace[:, 4] == spin):
            raise ValueError('The completed replan cases must keep constant simulator spin')
        row, raw_error = measure('replan', initial, initial, None, stats, trace)
        switch = np.searchsorted(trace[:, 0], REPLAN_AT)
        original_goal = trace[switch, 9:11] + [0., 2.]
        row['original_goal_error_m'] = math.dist(original_goal, trace[-1, 9:11])
        cases.append(row)
        traces.append((trace, raw_error))
    return cases, traces


def geometry_metrics(curve):
    original = Route([[0., 0.], [0., 2.]])
    path = curve(original, 0.)
    primitive_angles = []
    for piece in path.segments:
        samples = [piece.sample(s)[1] for s in np.linspace(0., piece.length, 2001)]
        primitive_angles.append(np.unwrap(samples))
    return {
        'max_connector_tangent_deg': math.degrees(max(primitive_angles[0])),
        'max_total_tangent_deg': math.degrees(max(map(max, primitive_angles))),
        'initial_tangent_deg': math.degrees(path.sample(0.)[1]),
        'planned_goal_offset_m': math.dist(original.points[-1], path.points[-1]),
    }


def trial(curve, label, offset_m=None, advance_m=None):
    runs, traces = evaluate(curve)
    geometry = (geometry_metrics(curve) if curve is not None else
                {'max_connector_tangent_deg': 90., 'max_total_tangent_deg': 90.,
                 'initial_tangent_deg': 90., 'planned_goal_offset_m': 0.})
    return {'geometry': label, 'offset_m': offset_m, 'advance_m': advance_m, **geometry, 'runs': runs}, traces


def worst(result, metric):
    return max(math.inf if row[metric] is None else row[metric] for row in result['runs'])


def select(candidates, label, deviation_limit, recovery_limit):
    feasible = [result for result in candidates if result['geometry'] == label
                and worst(result, 'peak_deviation_from_original_m') <= deviation_limit
                and worst(result, 'recovery_active_s') <= recovery_limit]
    return min(feasible, key=lambda result: worst(result, 'peak_active_deg'))


def plot(results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.6))
    fig.subplots_adjust(left=.10, right=.98, top=.81, bottom=.13, wspace=.30)
    fig.suptitle('Independent LiDAR fixture — 90° replan connectors', y=.98)
    target = Route([[0., 0.], [0., 2.]])
    for label, curve, traces, color, style in results:
        path = curve(target, 0.) if curve is not None else target
        pose = np.array([path.sample(s)[0] for s in np.linspace(0., .27, 1001)])
        axes[0].plot(100*pose[:, 0], 100*pose[:, 1], color=color, ls=style, lw=1.5, label=label)
        trace = traces[2][0]
        axes[1].plot(trace[:, 0]-REPLAN_AT, np.degrees(trace[:, 1]), color=color, ls=style, lw=1.5, label=label)
    axes[0].set(title='Geometry near the replan point', xlabel='Lateral offset (cm)', ylabel='Advance (cm)')
    axes[1].set(title='80 ms, −0.50 rad/s', xlabel='Time after replan (s)', ylabel='Error to active tangent (°)',
                xlim=(-.10, 1.65))
    axes[1].axhspan(-5, 5, color='#e8f3ed')
    for axis in axes:
        axis.grid(alpha=.24)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(.51, .922), ncol=4, frameon=False)
    fig.savefig(output, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    baseline, baseline_traces = trial(None, 'original')
    previous, previous_traces = trial(blend_replan, 'previous_short_connector')
    candidates = []
    pairs = itertools.chain(itertools.product((.010, .020, .031), (.058, .15, .25)),
                            itertools.product((.012, .014, .016), (.12, .15, .18)))
    for offset, advance in pairs:
        for exact_goal, label in ((False, 'parallel'), (True, 'original_goal')):
            curve = partial(connector, offset_m=offset, advance_m=advance, return_to_goal=exact_goal)
            result, _ = trial(curve, label, offset, advance)
            candidates.append(result)

    # Compare angle peaks among cases within 5 mm of the raw replan's worst deviation and no slower recovery.
    recovery_limit = worst(baseline, 'recovery_active_s')
    deviation_limit = worst(baseline, 'peak_deviation_from_original_m') + .005
    selected = [select(candidates, name, deviation_limit, recovery_limit) for name in ('parallel', 'original_goal')]
    displays = [('Raw replan', None, baseline_traces, '#575c61', '--'),
                ('Previous short curve', blend_replan, previous_traces, '#b34929', ':')]
    for selection, label, color in zip(selected, ('Parallel offset', 'Return to original goal'), ('#1168a2', '#21845b')):
        curve = partial(connector, offset_m=selection['offset_m'], advance_m=selection['advance_m'],
                        return_to_goal=selection['geometry']=='original_goal')
        _, traces = evaluate(curve)
        displays.append((label, curve, traces, color, '-'))
    summary = {'loaded_mass_kg': 1.5, 'max_deviation_selection_m': deviation_limit,
               'max_recovery_selection_s': recovery_limit, 'baseline': baseline, 'previous': previous,
               'selected': selected, 'candidates': candidates}
    (args.output_dir / 'replan_connector_results.json').write_text(json.dumps(summary, indent=2) + '\n')
    plot(displays, args.output_dir / 'replan_connector_comparison.png')


if __name__ == '__main__':
    main()
