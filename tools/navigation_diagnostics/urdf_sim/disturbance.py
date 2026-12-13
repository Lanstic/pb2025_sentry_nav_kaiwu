"""Deterministic inputs for the private navigation simulation. Distances in metres."""
from dataclasses import dataclass, replace
import heapq
import math
import numpy as np


@dataclass(frozen=True)
class Faults:
    spin: float = 0.
    odom_ms: float = 0.
    cloud_ms: float = 0.
    tf_ms: float = 0.
    xy_mm: float = 0.
    yaw_rad: float = 0.


def cases(levels=Faults(.15, 50., 100., 60., 15., .02)):
    suite = {'base': Faults()}
    for key, value in vars(levels).items():
        suite[key] = replace(Faults(), **{key: value})
    previous = suite['spin']
    for key, value in list(vars(levels).items())[1:]:
        previous = replace(previous, **{key: value})
        suite['mix_'+key] = previous
    return suite


# Axis-aligned rectangles (xmin, ymin, xmax, ymax) and successive map goals.
SCENES = {
    'wall': ([(-2., .60, 3., .75)], [(1.4, 0.)]),
    'corner': ([(.7, -2., 3., .4)], [(1.5, 1.10)]),
    'series': ([(-2., -.70, 3., -.55), (1.6, -.55, 1.8, 2.)],
               [(.8, 0.), (.8, .80), (.1, 1.10)]),
}


class Delay:
    def __init__(self):
        self.heap = []
        self.number = 0

    def send(self, now, delay_ms, callback, payload):
        self.number += 1
        heapq.heappush(self.heap, (now+delay_ms*.001, self.number, callback, payload))
        self.flush(now)

    def flush(self, now):
        while self.heap and self.heap[0][0] <= now:
            _, _, callback, payload = heapq.heappop(self.heap)
            callback(payload)


def noise(seed, index, levels):
    z = np.random.default_rng([seed, index]).standard_normal(3)
    return z * [levels.xy_mm/1000., levels.xy_mm/1000., levels.yaw_rad]


def clearance(p, blocks):
    return min(math.hypot(max(x0-p[0], p[0]-x1, 0.), max(y0-p[1], p[1]-y1, 0.))
               for x0, y0, x1, y1 in blocks) - .40


ANGLES = np.deg2rad(np.arange(360))
UNIT = np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))


def rays(origin, blocks):
    """Nearest intersection with a vertical obstacle in 360 horizontal directions."""
    inv = 1. / np.where(np.abs(UNIT) < 1e-12, 1e-12, UNIT)
    ranges = np.full(len(UNIT), np.inf)
    for x0, y0, x1, y1 in blocks:
        a = ([x0, y0]-origin)*inv
        b = ([x1, y1]-origin)*inv
        near = np.minimum(a, b).max(axis=1)
        far = np.maximum(a, b).min(axis=1)
        ranges = np.minimum(ranges, np.where((near >= 0) & (far >= near), near, np.inf))
    return ranges


def cross_track(track, plan):
    start, delta = plan[:-1], np.diff(plan, axis=0)
    offset = track[:, None, :] - start
    fraction = ((offset*delta).sum(axis=-1)/np.maximum((delta*delta).sum(axis=1), 1e-12))
    diff = offset - np.clip(fraction, 0., 1.)[:, :, None]*delta
    return np.sqrt((diff*diff).sum(axis=2).min(axis=1))
