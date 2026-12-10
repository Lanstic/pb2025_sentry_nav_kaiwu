"""Offline kinematic bench for an independent LiDAR mount. Uses no ROS or hardware I/O."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from lidar_mount_loopback import sample_path, scenario


STEP = .01
ENCODER_ZERO = math.radians(-1.32)
ENCODER_STEP = 2 * math.pi / 8192
BODY_SPEED_LIMIT = np.array([.80, 1.00])
TRANSLATION_ACCEL = 4.5
CRUISE_SPEED = .50
GOAL_SPEED = .20
APPROACH_DISTANCE = 1.00
APPROACH_TRANSITION = .65
MOUNT_PERIOD = .02
BASE_PERIOD = .05
PREVIEW_SETTINGS = dict(lookahead=.12, smoothing_tau=.10, reference_feedforward=.65)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Route:
    def __init__(self, points):
        points = np.asarray(points)
        self.points = points[np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9]]
        self.edges = np.diff(self.points, axis=0)
        self.lengths = np.linalg.norm(self.edges, axis=1)
        self.stations = np.r_[0.0, self.lengths.cumsum()]

    def project(self, position):
        offsets = position - self.points[:-1]
        fractions = np.clip(np.sum(offsets * self.edges, axis=1) / self.lengths ** 2, 0., 1.)
        distances = np.linalg.norm(offsets - self.edges * fractions[:, None], axis=1)
        index = int(distances.argmin())
        return self.stations[index] + fractions[index] * self.lengths[index], distances[index]

    def sample(self, distance):
        xy, angles = sample_path(self.points, [distance])
        return xy[0], float(angles[0])


def settling_time(errors, start):
    hold = round(.25 / STEP)
    tail = errors[start:]
    if len(tail) < hold:
        return None
    qualifying = np.convolve((tail <= 5.).astype(int), np.ones(hold, dtype=int), mode='valid')
    settled = np.flatnonzero(qualifying == hold)
    return float(settled[0] * STEP) if len(settled) else None


def simulate(name, spin, delay=.02, mount_rate_limit=2.0, use_calibration=True,
             lookahead=0., smoothing_tau=0., reference_feedforward=0.):
    if name == 'replan':
        route = Route([[0., 0.], [3., 0.]])
    else:
        route = Route(scenario(name)[3][0])

    position = route.points[0].copy()
    _, tangent = route.sample(0.)
    reference_yaw = tangent
    chassis_angle = chassis_rate = 0.
    joint_angle = tangent - math.pi/2 + math.radians(10.)
    joint_rate = requested_joint_rate = 0.
    body_velocity = np.zeros(2)
    arrived_since = None
    reached = False
    replan_at = None
    progress = 0.
    feedback = []
    samples = []
    base_updates = round(BASE_PERIOD / STEP)
    mount_updates = round(MOUNT_PERIOD / STEP)
    delay_steps = round(delay / STEP)
    calibrated_zero = ENCODER_ZERO if use_calibration else 0.0

    for index in range(round(28 / STEP)):
        elapsed = index * STEP
        if name == 'replan' and replan_at is None and elapsed >= 3.0:
            route = Route([position, position + [0., 2.]])
            progress = 0.
            replan_at = elapsed

        station, cross_track = route.project(position)
        progress = max(progress, station)
        _, true_tangent = route.sample(progress)
        goal_distance = float(np.linalg.norm(route.points[-1] - position))
        if index % base_updates == 0:
            target, _ = route.sample(progress + .25)
            tangent = true_tangent
            if lookahead:
                path_here, _ = route.sample(progress)
                path_ahead, _ = route.sample(progress + lookahead)
                chord = path_ahead - path_here
                if np.linalg.norm(chord) > 1e-6:
                    tangent = math.atan2(chord[1], chord[0])
            remaining = (goal_distance - (APPROACH_DISTANCE - APPROACH_TRANSITION)) / APPROACH_TRANSITION
            allowed_speed = GOAL_SPEED + (CRUISE_SPEED - GOAL_SPEED) * np.clip(remaining, 0., 1.)
            world_velocity = (target - position) * 2.8
            world_velocity *= min(1., allowed_speed / max(np.linalg.norm(world_velocity), 1e-9))

        if index % mount_updates == 0:
            raw_encoder = round(wrap(joint_angle + ENCODER_ZERO) / ENCODER_STEP) * ENCODER_STEP
            feedback.append((chassis_angle, chassis_rate, raw_encoder))
            ready = max(0, (index - delay_steps) // mount_updates)
            seen_angle, seen_rate, seen_encoder = feedback[ready]
            sensed_y_axis = seen_angle + seen_encoder - calibrated_zero + math.pi/2
            yaw_step = wrap(tangent - reference_yaw)
            if smoothing_tau:
                yaw_step *= -math.expm1(-MOUNT_PERIOD / smoothing_tau)
                # Keep the filtered world yaw reference inside the simulated joint's rate budget.
                yaw_step = float(np.clip(yaw_step, (seen_rate - mount_rate_limit) * MOUNT_PERIOD,
                                         (seen_rate + mount_rate_limit) * MOUNT_PERIOD))
            reference_yaw += yaw_step
            error = wrap(reference_yaw - sensed_y_axis)
            requested_joint_rate = 5.0 * error + reference_feedforward * yaw_step / MOUNT_PERIOD - seen_rate

        actual_y_axis = chassis_angle + joint_angle + math.pi / 2
        samples.append((elapsed, wrap(actual_y_axis - true_tangent), cross_track, goal_distance,
                        chassis_rate, joint_rate, abs(requested_joint_rate) > mount_rate_limit,
                        true_tangent, reference_yaw))
        if goal_distance < .07 and np.linalg.norm(body_velocity) < .10:
            if arrived_since is None:
                arrived_since = elapsed
            if elapsed - arrived_since >= .65:
                reached = True
                break
        else:
            arrived_since = None

        c, s = math.cos(chassis_angle), math.sin(chassis_angle)
        rotation = np.array([[c, -s], [s, c]])
        target_body = np.clip(rotation.T @ world_velocity, -BODY_SPEED_LIMIT, BODY_SPEED_LIMIT)
        change = np.clip((target_body - body_velocity) / .12, -TRANSLATION_ACCEL, TRANSLATION_ACCEL)
        body_velocity += STEP * change
        position += STEP * (rotation @ body_velocity)
        chassis_rate += np.clip(spin - chassis_rate, -1.5 * STEP, 1.5 * STEP)
        chassis_angle += chassis_rate * STEP

        target_rate = np.clip(requested_joint_rate, -mount_rate_limit, mount_rate_limit)
        joint_rate += STEP * np.clip((target_rate - joint_rate) / .08, -10., 10.)
        joint_angle += joint_rate * STEP

    rows = np.asarray(samples)
    abs_error = np.degrees(np.abs(rows[:, 1]))
    moving_or_settling = rows[:, 0] >= 1.0
    scored = abs_error[moving_or_settling]
    metrics = dict(
        route=name, spin_rad_s=spin, feedback_delay_s=delay, joint_rate_limit_rad_s=mount_rate_limit,
        lookahead_m=lookahead, yaw_smoothing_tau_s=smoothing_tau, reference_feedforward=reference_feedforward,
        calibrated=use_calibration, reached=reached, elapsed_s=float(rows[-1, 0]),
        signed_tail_error_deg=float(np.degrees(np.median(rows[-50:, 1]))),
        error_p95_deg=float(np.percentile(scored, 95)),
        error_peak_deg=float(scored.max()),
        time_above_10_deg_s=float(np.count_nonzero(scored > 10.) * STEP),
        cross_track_peak_m=float(rows[:, 2].max()),
        target_error_m=float(rows[-1, 3]),
        clipped_fraction=float(rows[:, 6].mean()),
        peak_reference_step_deg=float(np.degrees(max(abs(wrap(delta)) for delta in np.diff(rows[:, 8])))),
    )
    if replan_at is not None:
        start = int(np.searchsorted(rows[:, 0], replan_at))
        metrics['replan_recovery_s'] = settling_time(abs_error, start)
    if name == 'corner':
        events = [i for i, delta in enumerate(np.diff(rows[:, 7]), start=1) if abs(wrap(delta)) >= math.radians(5.)]
        metrics['last_bend_recovery_s'] = settling_time(abs_error, events[-1]) if events else None
    return metrics, rows


def plot(results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(9, 7.7))
    fig.subplots_adjust(left=.12, right=.98, bottom=.08, top=.86, hspace=.48)
    fig.suptitle('Independent LiDAR mount — simulated yaw feedback', y=.982)
    for name, axis in zip(('straight', 'corner', 'replan'), axes):
        axis.axhspan(-5, 5, color='#e8f3ed', label='±5°')
        for label, color in [('clockwise', '#1168a2'), ('counterclockwise', '#b34929')]:
            _, rows = results[f'{name}_{label}']
            axis.plot(rows[:, 0], np.degrees(rows[:, 1]), color=color, lw=1.55, label=label)
        if name == 'replan':
            axis.axvline(3., color='#575757', ls=':', lw=1.2, label='90° replan')
        axis.set(title=name.capitalize(), ylabel='Heading error (°)', xlim=(0., None))
        axis.grid(alpha=.23)
    handles, labels = axes[-1].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(.5, .946), frameon=False, ncol=4)
    axes[-1].set_xlabel('Time (s)')
    fig.savefig(output, dpi=175)
    plt.close(fig)


def plot_comparison(results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(11, 6.5))
    fig.subplots_adjust(left=.09, right=.98, top=.83, bottom=.10, wspace=.28, hspace=.52)
    fig.suptitle('LiDAR +Y heading error against the original path tangent', y=.98)
    for row, name in enumerate(('corner', 'replan')):
        for column, direction in enumerate(('clockwise', 'counterclockwise')):
            axis = axes[row, column]
            key = f'{name}_{direction}'
            axis.axhspan(-5, 5, color='#e8f3ed', label='±5°')
            for case, label, color, style in [(key, 'Baseline', '#595959', '--'),
                                              (f'{key}_optimized', 'Preview + yaw smoothing', '#1168a2', '-')]:
                _, samples = results[case]
                axis.plot(samples[:, 0], np.degrees(samples[:, 1]), color=color, ls=style, lw=1.55, label=label)
            if name == 'replan':
                axis.axvline(3., color='#7c4831', ls=':', lw=1.2, label='90° replan')
            axis.set(title=f'{name.capitalize()}, {direction}', xlim=(0., None), ylabel='Heading error (°)')
            axis.grid(alpha=.23)
            if row == 1:
                axis.set_xlabel('Time (s)')
    handles, labels = axes[1, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(.5, .93), frameon=False, ncol=4)
    fig.savefig(output, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    results = {}
    for name in ('straight', 'corner', 'replan'):
        for label, spin in [('clockwise', -.50), ('counterclockwise', .50)]:
            results[f'{name}_{label}'] = simulate(name, spin)
            results[f'{name}_{label}_optimized'] = simulate(name, spin, **PREVIEW_SETTINGS)
    results['replan_delay_80ms'] = simulate('replan', -.50, delay=.08)
    results['replan_rate_limit_065'] = simulate('replan', -.50, mount_rate_limit=.65)
    results['straight_zero_uncalibrated'] = simulate('straight', .50, use_calibration=False)
    results['replan_delay_80ms_optimized'] = simulate('replan', -.50, delay=.08, **PREVIEW_SETTINGS)
    results['replan_rate_limit_065_optimized'] = simulate('replan', -.50, mount_rate_limit=.65, **PREVIEW_SETTINGS)

    summary = {key: metrics for key, (metrics, _) in results.items()}
    (args.output_dir / 'results.json').write_text(json.dumps(summary, indent=2) + '\n')
    plot(results, args.output_dir / 'yaw_error.png')
    plot_comparison(results, args.output_dir / 'yaw_error_comparison.png')
    for key, metrics in summary.items():
        print(key, json.dumps(metrics))


if __name__ == '__main__':
    main()
