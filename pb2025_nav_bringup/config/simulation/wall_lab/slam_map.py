"""Pure occupancy-grid, self-filter and pose-delay helpers for slam_spin.py.

The production filters are mirrored here so unit tests can exercise the same
geometry without a ROS graph. slam_spin.py passes the real
tools/pointcloud_self_filter.ground_mask into filter_points().
"""
import numpy as np

from scene import GLOBAL, RADIUS, rotate, wrap

# Production pointcloud_self_filter defaults (2026-12-15 waypoint_test).
CYLINDER_RADIUS = .50
CYLINDER_Z_MIN = 0.
CYLINDER_Z_MAX = 1.0
PROJECT_Z_MIN = -.35
PROJECT_Z_MAX = 1.5


def filter_points(points, mode, ground_func=None):
    """Return (keep_mask, stats) for body-frame points relative base_footprint.

    mode:
      raw       no filter
      cylinder  remove r <= 0.5 m, 0 <= z <= 1.0 m
      ground    remove points classified as floor by ground_func
      full      cylinder followed by ground_func (production order)
    """
    if mode not in ('raw', 'cylinder', 'ground', 'full'):
        raise ValueError(f'unknown filter mode: {mode}')
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    r2 = x*x + y*y
    inside = (r2 <= CYLINDER_RADIUS**2) & (z >= CYLINDER_Z_MIN) & (z <= CYLINDER_Z_MAX)
    keep = ~inside if mode in ('cylinder', 'full') else np.ones(len(points), bool)
    ground = np.zeros(len(points), bool)
    if mode in ('ground', 'full') and ground_func is not None:
        ground = np.asarray(ground_func(x, y, z), dtype=bool)
        keep &= ~ground
    stats = dict(points=len(points), cylinder_removed=int(inside.sum()),
                 ground_removed=int(ground.sum()), kept=int(keep.sum()))
    return keep, stats


def project_scan(points, z_min=PROJECT_Z_MIN, z_max=PROJECT_Z_MAX):
    """Height window used by pointcloud_to_laserscan before 2D rastering."""
    return (points[:, 2] >= z_min) & (points[:, 2] <= z_max)


def transform_points(points, pose):
    """Rotate body-frame points by pose yaw and translate into the map frame.

    pose = (x, y, yaw). Points are already in the chassis/yaw-centre frame
    used by scene.World.scan (z is height above base_footprint).
    """
    x, y, yaw = pose
    px, py = rotate(points[:, 0], points[:, 1], yaw)
    return np.column_stack((px + x, py + y, points[:, 2]))


def map_shift(points, pose, truth):
    """Point displacement between an estimated pose and truth for one scan."""
    a = transform_points(points, pose)
    b = transform_points(points, truth)
    return np.linalg.norm(a[:, :2] - b[:, :2], axis=1)


def pose_history(history, stamp):
    """Interpolate (x, y, yaw_unwrapped) from sorted (stamp,x,y,yaw) samples."""
    if not history:
        raise ValueError('empty pose history')
    if stamp <= history[0][0]:
        return np.asarray(history[0][1:], float)
    if stamp >= history[-1][0]:
        return np.asarray(history[-1][1:], float)
    stamps = np.array([h[0] for h in history])
    i = int(np.searchsorted(stamps, stamp, side='right'))
    t0, t1 = stamps[i-1], stamps[i]
    a = np.asarray(history[i-1][1:], float)
    b = np.asarray(history[i][1:], float)
    f = (stamp - t0) / (t1 - t0)
    out = a + f * (b - a)
    out[2] = wrap(out[2])
    return out


def delayed_pose(history, stamp, delay):
    """Pose published by a TF path that lags its source by delay seconds."""
    if delay <= 0:
        return pose_history(history, stamp)
    return pose_history(history, max(0., stamp - delay))


def predict_pose(history, stamp, delay):
    """Delayed pose extrapolated back to stamp with constant planar velocity."""
    delayed = delayed_pose(history, stamp, delay)
    if delay <= 0 or len(history) < 2:
        return delayed
    t_query = max(0., stamp - delay)
    older_t = max(history[0][0], t_query - .05)
    dt = t_query - older_t
    if dt <= 0:
        return delayed
    older = pose_history(history, older_t)
    vx, vy = (delayed[0] - older[0]) / dt, (delayed[1] - older[1]) / dt
    wyaw = wrap(delayed[2] - older[2]) / dt
    yaw = wrap(delayed[2] + wyaw * delay)
    return np.array([delayed[0] + vx * delay, delayed[1] + vy * delay, yaw])


class OccupancyMap:
    """0.05 m occupancy grid in the archived world coordinate frame."""

    def __init__(self, bounds=GLOBAL, resolution=.05, min_hits=1):
        self.bounds = np.asarray(bounds, float)
        self.resolution = resolution
        self.min_hits = int(min_hits)
        x0, y0, x1, y1 = self.bounds
        self.width = int(round((x1 - x0) / resolution))
        self.height = int(round((y1 - y0) / resolution))
        self.hits = np.zeros((self.height, self.width), np.uint16)
        self.occupied = np.zeros((self.height, self.width), bool)
        self.extent = None

    def mark(self, points_world):
        x, y = points_world[:, 0], points_world[:, 1]
        x0, y0 = self.bounds[:2]
        ix = np.floor((x - x0) / self.resolution).astype(int)
        iy = np.floor((y - y0) / self.resolution).astype(int)
        ok = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        if not ok.any():
            return 0
        flat = np.unique(iy[ok] * self.width + ix[ok])
        iy, ix = flat // self.width, flat % self.width
        before = int(self.occupied.sum())
        self.hits[iy, ix] += 1
        self.occupied[iy, ix] = self.hits[iy, ix] >= self.min_hits
        box = (ix.min(), iy.min(), ix.max(), iy.max())
        if self.extent is None:
            self.extent = box
        else:
            e = self.extent
            self.extent = (min(e[0], box[0]), min(e[1], box[1]),
                           max(e[2], box[2]), max(e[3], box[3]))
        return int(self.occupied.sum()) - before

    def cell_centres(self):
        xs = self.bounds[0] + (np.arange(self.width) + .5) * self.resolution
        ys = self.bounds[1] + (np.arange(self.height) + .5) * self.resolution
        return np.meshgrid(xs, ys)

    def extent_margin(self, xy):
        """Robot-centre margin to the observed occupied map bounding box."""
        if self.extent is None:
            return -np.inf
        ix0, iy0, ix1, iy1 = self.extent
        x0 = self.bounds[0] + ix0 * self.resolution
        x1 = self.bounds[0] + (ix1 + 1) * self.resolution
        y0 = self.bounds[1] + iy0 * self.resolution
        y1 = self.bounds[1] + (iy1 + 1) * self.resolution
        x, y = float(xy[0]), float(xy[1])
        return float(min(x - x0, x1 - x, y - y0, y1 - y) - RADIUS)


def map_metrics(world, path, occupancy, robot_xy=None):
    """Compare the realised 2-D occupancy map with the synthetic world truth."""
    cx, cy = occupancy.cell_centres()
    occ = occupancy.occupied
    dist = world.distance(cx, cy)
    path = np.asarray(path, float)
    corridor = np.min(np.hypot(cx[None, :, :] - path[:, 0, None, None],
                               cy[None, :, :] - path[:, 1, None, None]), axis=0) <= 1.5
    free = (dist > .20) & corridor
    wall = (dist <= .10) & corridor
    low = np.zeros_like(occ)
    for x, y, X, Y, _ in world.low_boxes:
        low |= (cx >= x - .05) & (cx <= X + .05) & (cy >= y - .05) & (cy <= Y + .05)
    result = dict(occupied_cells=int(occ.sum()),
                  false_free_cells=int(np.count_nonzero(occ & free)),
                  wall_cells=int(np.count_nonzero(occ & wall)),
                  low_cells=int(np.count_nonzero(occ & low)))
    if robot_xy is not None:
        margins = [occupancy.extent_margin(p) for p in np.asarray(robot_xy)]
        result['min_bound_margin_m'] = float(min(margins))
        result['bounds_warnings'] = int(sum(m < 0. for m in margins))
    return result
