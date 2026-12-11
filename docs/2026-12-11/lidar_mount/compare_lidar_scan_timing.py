"""Synthetic 2-D wall reconstruction for an independent stationary LiDAR fixture."""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np


SCAN_PERIOD = 0.100
ENCODER_PERIOD = 0.020
RANGE_NOISE = 0.004


def rotate(points, angle):
    x, y = points.T
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.column_stack((cosine * x - sine * y, sine * x + cosine * y))


@dataclass
class Sequence:
    points: np.ndarray
    wall_axis: np.ndarray
    wall_distance: np.ndarray
    shot_times: np.ndarray
    scan_centers: np.ndarray
    encoder_times: np.ndarray
    encoder_yaw: np.ndarray

    def world_points(self, times, yaw_bias=0.0):
        if np.min(times) < self.encoder_times[0] or np.max(times) > self.encoder_times[-1]:
            raise ValueError('Shot times extend beyond the encoder recording')
        yaw = np.interp(times, self.encoder_times, self.encoder_yaw)
        return rotate(self.points, yaw + yaw_bias)

    def wall_error(self, world_points):
        coordinate = world_points[np.arange(len(world_points)), self.wall_axis]
        return np.abs(coordinate - self.wall_distance)


def make_sequence(rate, varying, seed):
    rng = np.random.default_rng(seed)
    starts = np.repeat(np.arange(0., 4., SCAN_PERIOD), 150)
    shots = starts + np.tile(np.arange(150) * (SCAN_PERIOD / 150), 40)
    axis = rng.integers(0, 2, len(shots))
    wall_distance = np.where(axis == 0, 3.5, 4.5)
    points = np.column_stack((wall_distance, rng.uniform(-2.5, 2.5, len(shots))))
    points[axis == 1] = points[axis == 1, ::-1]

    def yaw(t):
        return rate * t + (0.08 * np.sin(1.2 * t) if varying else 0.)

    sensor = rotate(points, -yaw(shots))
    sensor += rng.normal(0., RANGE_NOISE, (len(shots), 1)) * sensor / np.linalg.norm(sensor, axis=1, keepdims=True)
    encoder_times = np.arange(-.25, 4.25, ENCODER_PERIOD)
    return Sequence(sensor, axis, wall_distance, shots, starts + SCAN_PERIOD / 2,
                    encoder_times, yaw(encoder_times))


def fit_clock_shift(sequences, stamped_times):
    # Calibrate against known walls using separate clockwise and counterclockwise recordings.
    def score(candidate):
        residuals = [seq.wall_error(seq.world_points(times - candidate))
                     for seq, times in zip(sequences, stamped_times)]
        return np.mean(np.square(residuals))

    return min(np.arange(-120, 121) / 1_000, key=score)


def evaluate_sequence(sequence, delay, fitted_shift):
    stamped = sequence.shot_times + delay
    return {
        'on_time': sequence.world_points(sequence.shot_times),
        # The offline projection uses the same capture times even if transport is late.
        'arrival_late_only': sequence.world_points(sequence.shot_times),
        'whole_scan_center': sequence.world_points(sequence.scan_centers),
        'biased_clock': sequence.world_points(stamped),
        'calibrated_clock': sequence.world_points(stamped - fitted_shift),
        'fixed_yaw_bias_1deg': sequence.world_points(sequence.shot_times, np.deg2rad(1.)),
    }


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    output = parser.parse_args().output_dir
    output.mkdir(parents=True, exist_ok=True)

    training = [make_sequence(rate, False, i) for i, rate in enumerate((-.5, .5))]
    held_out = {name: make_sequence(rate, varies, i + len(training))
                for i, (name, rate, varies) in enumerate((('static', 0., False),
                                                          ('clockwise', -.38, True),
                                                          ('counterclockwise', .38, True)))}
    report = {'scan_period_s': SCAN_PERIOD, 'encoder_period_s': ENCODER_PERIOD,
              'radial_noise_sigma_m': RANGE_NOISE, 'cases': {}}
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.9), sharex=True, sharey=True, layout='constrained')

    for delay in (.020, .080):
        fitted_shift = fit_clock_shift(training, [seq.shot_times + delay for seq in training])
        if abs(delay - fitted_shift) > .001:
            raise RuntimeError('Calibration did not recover the injected clock skew')
        case = {'fit_ms': round(1_000 * fitted_shift, 1),
                'transport_delay_in_arrival_late_only_ms': round(delay * 1_000),
                'wall_error_p95_mm': {}}
        report['cases'][str(round(delay * 1_000))] = case
        for name, sequence in held_out.items():
            reconstructions = evaluate_sequence(sequence, delay, fitted_shift)
            metrics = {k: round(float(np.percentile(sequence.wall_error(points), 95) * 1_000), 3)
                       for k, points in reconstructions.items()}
            if metrics['calibrated_clock'] > metrics['on_time'] + 1.5:
                raise RuntimeError('Calibration did not generalize to the held-out sequence')
            case['wall_error_p95_mm'][name] = metrics
            if delay == .080 and name == 'counterclockwise':
                for axis, key, color, title in zip(axes, ('biased_clock', 'calibrated_clock'),
                                                    ('#bf5b27', '#247a77'), ('Clock skew', 'After calibration')):
                    wall = reconstructions[key][sequence.wall_axis == 0]
                    axis.scatter(wall[:, 1], (wall[:, 0] - 3.5) * 1_000, s=2, alpha=.25, color=color)
                    axis.axhline(0, color='#243744', lw=1.)
                    axis.set(title=f'{title}\nBoth walls P95: {metrics[key]:.1f} mm', xlabel='Along the wall (m)')
                    axis.grid(alpha=.22)
    axes[0].set_ylabel('Signed error normal to wall (mm)')
    fig.suptitle('Fixed LiDAR fixture, 80 ms synthetic timestamp skew')
    fig.savefig(output / 'scan_timing_comparison.png', dpi=165)
    plt.close(fig)
    (output / 'scan_timing_results.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
