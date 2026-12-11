"""Offline whole-path Bézier comparison for the independent LiDAR fixture."""

import argparse
import itertools
import json
import math
from pathlib import Path

import numpy as np

from compare_lidar_final_transition import FinalTransitionRoute, QuinticBlend
from compare_lidar_rounded_corners import RoundedRoute, Route, Segment, scenario, turning_vertices, wrap
from lidar_mount_closed_loop import BARE_YAW_INERTIA, PREVIEW_SETTINGS, fixture_inertia, settling_time, simulate


ENTRY_M = .031
EXIT_M = .058
REPLAN_AT = 3.


class BlendedRoute(RoundedRoute):
    def __init__(self, points, segments):
        self.points, self.segments = points, segments
        self.stations = np.r_[0., np.cumsum([segment.length for segment in segments])]
        for before, after in zip(segments, segments[1:]):
            if math.dist(before.end, after.start) > 1e-8 or abs(wrap(before.end_heading-after.heading)) > 1e-8:
                raise ValueError('A path join does not preserve position and tangent')


def blend_polyline(original):
    vertices = turning_vertices(original)
    if len(vertices) == 2:
        return original

    edges = np.diff(vertices, axis=0)
    lengths = np.linalg.norm(edges, axis=1)
    directions = edges / lengths[:, None]
    headings = np.arctan2(edges[:, 1], edges[:, 0])
    incoming = np.r_[0., np.full(len(vertices)-2, ENTRY_M), 0.]
    outgoing = np.r_[0., np.full(len(vertices)-2, EXIT_M), 0.]
    occupied = outgoing[:-1] + incoming[1:]
    scale = min(1., float(np.min(.95 * lengths / occupied)))
    incoming *= scale
    outgoing *= scale

    segments = []
    for i, (direction, heading, length) in enumerate(zip(directions, headings, lengths)):
        start = vertices[i] + outgoing[i] * direction
        segment = Segment(start, heading, length - outgoing[i] - incoming[i+1])
        segments.append(segment)
        if i < len(edges)-1:
            vertex = vertices[i+1]
            exit_point = vertex + outgoing[i+1] * directions[i+1]
            segments.append(QuinticBlend(segment.end, vertex, exit_point))
    return BlendedRoute(vertices[[0, -1]], segments)


def blend_replan(original, incoming):
    start, goal = original.points
    outgoing = original.edges[0] / original.lengths[0]
    heading = math.atan2(outgoing[1], outgoing[0])
    lead = start + ENTRY_M * np.array([math.cos(incoming), math.sin(incoming)])
    exit_length = min(EXIT_M, original.lengths[0] / 2)
    exit_point = start + exit_length * outgoing
    blend = QuinticBlend(start, lead, exit_point, exit_anchor=start)
    if abs(wrap(blend.heading - incoming)) > 1e-8:
        raise ValueError('The new path must carry over the previous tangent')
    return BlendedRoute(np.array([start, goal]), [blend, Segment(exit_point, heading, original.lengths[0]-exit_length)])


def measure(name, path, original, last_corner, stats, rows):
    time, pose = rows[:, 0], rows[:, 9:11]
    if name == 'replan':
        event = int(np.searchsorted(time, REPLAN_AT))
        raw_replan = Route([pose[event], pose[event] + [0., 2.]])
        phases = [(original, pose[:event]), (raw_replan, pose[event:])]
    else:
        phases = [(original, pose)]
        event = int(np.searchsorted(rows[:, 11], path.project(last_corner)[0]-1e-9)) if name == 'corner' else 0

    raw_angles, deviations = [], []
    for reference, positions in phases:
        for position in positions:
            station, deviation = reference.project(position)
            raw_angles.append(reference.sample(station)[1])
            deviations.append(deviation)
    difference = rows[:, 1] + rows[:, 7] - raw_angles
    signed_raw_error = np.arctan2(np.sin(difference), np.cos(difference))
    raw_abs = np.degrees(np.abs(signed_raw_error))
    active_abs = np.degrees(np.abs(rows[:, 1]))
    return {
        'spin_rad_s': stats['spin_rad_s'], 'delay_s': stats['feedback_delay_s'],
        'peak_active_deg': stats['error_peak_deg'], 'peak_raw_deg': float(raw_abs[time >= 1.].max()),
        'recovery_active_s': settling_time(active_abs, event), 'recovery_raw_s': settling_time(raw_abs, event),
        'peak_deviation_from_original_m': float(max(deviations)), 'event_time_s': float(time[event]),
        'elapsed_s': stats['elapsed_s'], 'reached': stats['reached'],
    }, signed_raw_error


def plot(traces, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.5))
    fig.subplots_adjust(left=.10, right=.98, top=.82, bottom=.10, wspace=.28, hspace=.40)
    fig.suptitle('Independent LiDAR fixture — whole-path Bézier timing', y=.982)
    for indices, axis in np.ndenumerate(axes):
        row, col = indices
        delay = (.02, .08)[row]
        name, baseline = ('corner', 'last_corner_only') if col == 0 else ('replan', 'original')
        before, _ = traces[(name, .50, delay, baseline)]
        after, raw_error = traces[(name, .50, delay, 'whole_path')]
        axis.axhspan(-5, 5, color='#e8f3ed')
        axis.plot(before[:, 0], np.degrees(before[:, 1]), color='#555b62', ls='--', label='Baseline')
        axis.plot(after[:, 0], np.degrees(after[:, 1]), color='#1168a2', label='To driven Bézier path')
        if name == 'replan':
            axis.plot(after[:, 0], np.degrees(raw_error), color='#b34929', ls=':', label='To raw replanned path')
            axis.set_xlim(REPLAN_AT-.35, REPLAN_AT+1.7)
            axis.axvline(REPLAN_AT, color='#969696', lw=.9, ls=':')
        axis.set(title=f'{name.capitalize()}, {int(delay*1000)} ms', ylabel='Heading error (°)')
        if row == 1:
            axis.set_xlabel('Time (s) at +0.50 rad/s')
        axis.grid(alpha=.20)
    handles, labels = axes[0, 1].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(.54, .935), frameon=False, ncol=3)
    fig.savefig(output, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    corners = Route(scenario('corner')[3][0])
    tail_only = FinalTransitionRoute(RoundedRoute(corners, .25, .12), ENTRY_M, EXIT_M)
    last_corner = tail_only.vertices[-2]
    whole = blend_polyline(corners)
    straight = Route(scenario('straight')[3][0])
    initial_replan = Route([[0., 0.], [3., 0.]])
    cases = [
        ('straight', straight, [('original', straight), ('whole_path', blend_polyline(straight))]),
        ('corner', corners, [('original', corners), ('last_corner_only', tail_only), ('whole_path', whole)]),
        ('replan', initial_replan, [('original', initial_replan), ('whole_path', initial_replan)]),
    ]
    results, traces = [], {}
    for name, original, paths in cases:
        for (label, path), delay, spin in itertools.product(paths, (.02, .08), (-.50, .50)):
            replan = blend_replan if name == 'replan' and label == 'whole_path' else None
            stats, rows = simulate(name, spin, delay=delay, start_at_spin=True, path=path,
                                   replan_geometry=replan, yaw_inertia_ratio=fixture_inertia(1.5, 0.) / BARE_YAW_INERTIA,
                                   **PREVIEW_SETTINGS)
            if not stats['reached'] or not np.all(rows[:, 4] == spin):
                raise ValueError('Each comparison requires a complete run at the prescribed spin')
            result, raw_error = measure(name, path, original, last_corner, stats, rows)
            results.append({'scenario': name, 'geometry': label, **result})
            traces[(name, spin, delay, label)] = rows, raw_error
    summary = {'load_kg': 1.5, 'entry_m': ENTRY_M, 'exit_m': EXIT_M,
               'continuous_bends': sum(isinstance(segment, QuinticBlend) for segment in whole.segments),
               'cases': results}
    (args.output_dir / 'whole_path_blend_results.json').write_text(json.dumps(summary, indent=2) + '\n')
    plot(traces, args.output_dir / 'whole_path_blend_comparison.png')


if __name__ == '__main__':
    main()
