"""Re-evaluate stationary registered_scan archives without ROS publishers.

Each NPZ holds stacked XYZ points (a), frame offsets including the final count
(offsets), and the corresponding base translations in the cloud frame (centres).
"""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pointcloud_self_filter import ground_mask


def frames(path):
    with np.load(path) as raw:
        points, offsets, centres = (raw[key] for key in ('a', 'offsets', 'centres'))
    if (offsets.shape != (len(centres)+1,) or offsets[0] != 0 or
            offsets[-1] != len(points) or np.any(np.diff(offsets) < 0)):
        raise ValueError('Invalid frame offsets')
    for i, centre in enumerate(centres):
        yield points[offsets[i]:offsets[i+1]] - centre


def replay(path):
    total = retained = 0
    for points in frames(path):
        x, y, z = points.T
        r = np.hypot(x, y)
        near = (r > .5) & (r < .9) & (z >= -.35) & (z <= 1.5)
        total += near.sum()
        retained += (near & ~ground_mask(x, y, z)).sum()
    return total, retained


def boxes(path, writer):
    writer.writerow(['side_samples', 'height_mm', 'frames', 'detected', 'top_points', 'retained'])
    for side in (3, 5):
        axis = np.linspace(-.04, .04, side)
        xx, yy = np.meshgrid(axis, axis)
        for mm in (10, 15, 20, 25, 30, 50):
            top = np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, mm*.001)))
            count = detected = retained = 0
            for index, points in enumerate(frames(path)):
                x, y, z = points.T
                r = np.hypot(x, y)
                candidates = points[(r > .6) & (r < 1.4) & (np.abs(z) < .012)]
                if not len(candidates):
                    continue
                # Remove occluded floor, then add only the 80 mm square top.
                centre = candidates[index % len(candidates)]
                outside = points[(abs(x-centre[0]) > .05) | (abs(y-centre[1]) > .05)]
                mask = ground_mask(*np.vstack([outside, top + centre]).T)
                visible = np.count_nonzero(~mask[len(outside):])
                count += 1
                detected += int(visible > 0)
                retained += visible
            writer.writerow([side, mm, count, detected, count*len(top), retained])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archives', type=Path, nargs='+')
    parser.add_argument('--boxes', action='store_true', help='Inject targets into first archive')
    args = parser.parse_args()
    csv_out = csv.writer(sys.stdout, lineterminator='\n')
    if args.boxes:
        boxes(args.archives[0], csv_out)
    else:
        csv_out.writerow(['sample', 'near_points', 'retained'])
        for file in args.archives:
            csv_out.writerow([file.parent.name, *replay(file)])
