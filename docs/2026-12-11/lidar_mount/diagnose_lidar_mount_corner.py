"""Attribute corner heading errors in the offline, independent LiDAR mount model."""

import argparse
import json
from pathlib import Path

import numpy as np

from lidar_mount_closed_loop import BARE_YAW_INERTIA, PREVIEW_SETTINGS, fixture_inertia, simulate


def angular_difference(next_angle, previous_angle):
    delta = next_angle - previous_angle
    return np.arctan2(np.sin(delta), np.cos(delta))


def measure(samples, stats):
    times, error, tangent = samples[:, 0], samples[:, 1], samples[:, 7]
    world_axis = error + tangent
    after_startup = np.flatnonzero(times >= 1.)
    peak = after_startup[np.abs(error[after_startup]).argmax()]
    delta_tangent = angular_difference(tangent[1:], tangent[:-1])
    folds = np.flatnonzero(np.abs(np.degrees(delta_tangent)) >= 5.) + 1
    fold = folds[np.abs(times[folds] - times[peak]).argmin()]

    axis_step = angular_difference(world_axis[fold], world_axis[fold-1])
    path_step = delta_tangent[fold-1]
    old_tangent_error = angular_difference(world_axis[fold], tangent[fold-1])
    measured_step = angular_difference(error[fold], error[fold-1])
    if abs(angular_difference(measured_step, axis_step - path_step)) > 1e-9:
        raise ValueError('Fold error change does not match the two angle changes')

    return {
        'spin_rad_s': stats['spin_rad_s'],
        'delay_s': stats['feedback_delay_s'],
        'peak_deg': float(np.degrees(abs(error[peak]))),
        'p95_deg': stats['error_p95_deg'],
        'peak_time_s': float(times[peak]),
        'nearest_fold_time_s': float(times[fold]),
        'peak_minus_fold_s': float(times[peak] - times[fold]),
        'path_tangent_step_deg': float(np.degrees(path_step)),
        'sensor_yaw_step_deg': float(np.degrees(axis_step)),
        'error_before_fold_deg': float(np.degrees(error[fold-1])),
        'error_at_fold_deg': float(np.degrees(error[fold])),
        'fold_error_with_previous_tangent_deg': float(np.degrees(old_tangent_error)),
        'last_fold_recovery_s': stats['last_bend_recovery_s'],
    }


def plot(results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(10, 6), sharex='col', sharey='row')
    fig.subplots_adjust(left=.11, right=.98, top=.84, bottom=.11, wspace=.13, hspace=.28)
    fig.suptitle('Independent 1.5 kg LiDAR mount at +0.50 rad/s', y=.982)
    for column, delay in enumerate((.02, .08)):
        summary, rows = results[(.50, delay)]
        times = rows[:, 0] - summary['nearest_fold_time_s']
        previous = np.searchsorted(rows[:, 0], summary['nearest_fold_time_s']) - 1
        reference = rows[previous, 7]
        index = (times >= -.35) & (times <= .55)
        x = times[index]
        tangent = np.degrees(angular_difference(rows[index, 7], reference))
        sensor = np.degrees(angular_difference(rows[index, 1] + rows[index, 7], reference))
        peak_at = summary['peak_minus_fold_s']

        top, bottom = axes[:, column]
        top.set_title(f'{int(delay * 1000)} ms feedback delay')
        top.step(x, tangent, where='post', color='#2e3239', lw=1.5, label='Raw path tangent')
        top.plot(x, sensor, color='#1168a2', lw=1.9, label='LiDAR +Y heading')
        bottom.axhspan(-5, 5, color='#e8f3ed')
        bottom.plot(x, np.degrees(rows[index, 1]), color='#1168a2', lw=1.9)
        i = np.searchsorted(rows[:, 0], summary['peak_time_s'])
        bottom.scatter(peak_at, np.degrees(rows[i, 1]), color='#b34929', s=26, zorder=4, label='Peak error')
        bottom.set_xlabel('Time relative to corner (s)')
        for axis in (top, bottom):
            axis.axvline(0., color='#7e7e7e', ls=':', lw=1.15)
            axis.grid(alpha=.22)
    axes[0, 0].set_ylabel('Heading change (°)')
    axes[1, 0].set_ylabel('Signed error (°)')
    handles, labels = axes[0, 0].get_legend_handles_labels()
    peak_handles, peak_labels = axes[1, 0].get_legend_handles_labels()
    fig.legend(handles + peak_handles, labels + peak_labels, loc='upper center',
               bbox_to_anchor=(.53, .938), ncol=3, frameon=False)
    fig.savefig(output, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    inertia = fixture_inertia(1.5, 0.)
    results = {}
    for spin in (-.50, .50):
        for delay in (0., .02, .05, .08):
            stats, samples = simulate('corner', spin, delay=delay, start_at_spin=True,
                                      yaw_inertia_ratio=inertia / BARE_YAW_INERTIA, **PREVIEW_SETTINGS)
            results[(spin, delay)] = measure(samples, stats), samples
    summary = {'centered_load_kg': 1.5, 'assumed_yaw_inertia_kg_m2': inertia,
               'cases': [stats for stats, _ in results.values()]}
    (args.output_dir / 'corner_diagnosis.json').write_text(json.dumps(summary, indent=2) + '\n')
    plot(results, args.output_dir / 'corner_diagnosis.png')


if __name__ == '__main__':
    main()
