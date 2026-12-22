"""One set of rectangles for Gazebo collisions, ray intersections and map costs."""
from pathlib import Path
import sqlite3
import struct
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
CASES = ('parallel', 'oblique', 'inner', 'outer', 'spin', 'plane', 'gap', 'tight',
         'blocked', 'low', 'obstacle', 'low_chain')
# power2 global_costmap. Its one-metre outer strip is unknown.
GLOBAL = np.array([-10.3384076, -1.70986515, 10.2615927, 6.59013497])
RADIUS = .4
# Legacy MID360S mount retained for the existing single-radar chain.
MOUNT = np.array([0., .15, .42])
# Mounts from 27sentry_v2 CAD (base_footprint -> sensor reference, metres).
MID_URDF_MOUNT = np.array([.009894623449304196, .14074051419971997, .3638060470527799])
T100_MOUNT = np.array([-.03612371359579597, -.14911038120196998, .3297917235630499])
DEFAULT_T100_CACHE = Path('/home/whiper/27sentry_v2_ros2/dual_lidar_gazebo/cache')
GRID = (np.arange(100) - 49.5)*.05


def load_t100_cache(directory, mode='full'):
    """Load the T100 ray-direction template (body frame, mount rotation applied)."""
    path = Path(directory) / f'{mode}.npz'
    if not path.is_file():
        raise FileNotFoundError(f'T100 scan cache not found: {path}')
    with np.load(path) as data:
        return dict(dirs=data['dirs'].astype(float),
                    offset=data['offset'].astype(int),
                    block=data['block'].astype(bool),
                    frames=len(data['offset']) - 1)


def wrap(x):
    return (x + np.pi) % (2*np.pi) - np.pi


def rotate(x, y, a):
    return x*np.cos(a)-y*np.sin(a), x*np.sin(a)+y*np.cos(a)


def line(a, b):
    return np.linspace(a, b, int(np.linalg.norm(np.subtract(a, b))/.025)+1)


class World:
    def __init__(self, name, file, dynamic=None, lidar_pitch_offset=0.0):
        self.name = name
        self.dynamic = dynamic
        # Additional physical lidar pitch (degrees) relative to the archived
        # scan pattern; negative tilts the field of view downward.
        self.lidar_pitch_offset = float(lidar_pitch_offset)
        if name == 'narrow':
            # Straight 1.10 m wide corridor along -X: the 0.8 m robot keeps
            # ~0.15 m clearance per side when centered.
            self.boxes = [(-6., -4., -5.9, 8.), (6., -4., 6.1, 8.),
                          (-6., -4., 6., -3.9), (-6., 8., 6., 8.1),
                          (-3.0, 0.55, 1.0, 0.70),
                          (-3.0, -0.70, 1.0, -0.55)]
            self.low_boxes = []
            self.path = line((0, 0), (-2.8, 0))
        elif name in ('open', 'open_trap'):
            self.boxes = [(-6., -4., -5.9, 8.), (6., -4., 6.1, 8.),
                          (-6., -4., 6., -3.9), (-6., 8., 6., 8.1)]
            self.low_boxes = []
            if name == 'open_trap':
                # Static obstacle close to the start so the robot begins in
                # its costmap inflation zone without physical contact.
                self.boxes.append((-1.20, -0.30, -0.60, 0.30))
            # Use the west (-X) sector visible in the archived static bag.
            self.path = line((0, 0), (-4.5, 0))
        else:
            right = {'oblique': 1.35, 'outer': 4.8, 'tight': .45, 'obstacle': 2.2}.get(name, .55)
            top = 2.80 if name in ('spin', 'inner', 'gap') else 5.4
            bottom = (-5., -.75, 5., -.55) if name == 'obstacle' else (-5., -.75, 5., -.65)
            self.boxes = [(-5., -.65, -4.9, 5.6), (right, -.65, right+.1, 5.6),
                          bottom, (-5., top, 5., top+.1)]
            self.low_boxes = []
            if name == 'obstacle':
                self.boxes.append((.25, 1.4, .75, 1.9))
            elif name == 'chain_obstacle':
                self.boxes.append((-1.9, -.35, -1.5, .25))
            elif name == 'low':
                self.low_boxes.append((-1.20, 1.8, -.90, 2.1, .08))
            elif name == 'low_chain':
                self.low_boxes.append((-1.20, 1.8, -.90, 2.1, .08))
                self.low_boxes.append((-.95, .90, -.65, 1.25, .015))
            if name == 'outer':
                self.boxes.append((.55, -.65, 4.85, 1.45))
                a = np.linspace(np.pi, np.pi/2, 36)
                arc = np.c_[.55+.55*np.cos(a), 1.45+.55*np.sin(a)]
                self.path = np.vstack([line((0, 0), arc[0])[:-1], arc, line(arc[-1], (3., 2.))[1:]])
            elif name == 'chain_outer':
                # Right turn in the bag's visible sector: west, then a 60 deg
                # clockwise arc followed by a short straight exit.
                a = np.linspace(-np.pi/2, -5*np.pi/6, 36)
                arc = np.c_[-1.2+.6*np.cos(a), .6+.6*np.sin(a)]
                self.path = np.vstack([line((0, 0), (-1.2, 0.))[:-1], arc,
                                       line(arc[-1], (-2.32, 1.34))[1:]])
            elif name == 'low_chain':
                self.path = line((0, 0), (-2.8, 0.))
            elif name == 'chain_obstacle':
                self.path = line((0, 0), (-2.8, .8))
            elif top == 2.80:
                a = np.linspace(0., np.pi/2, 42)
                arc = np.c_[-.65+.65*np.cos(a), 1.6+.65*np.sin(a)]
                self.path = np.vstack([line((0, 0), arc[0])[:-1], arc, line(arc[-1], (-2.5, 2.25))[1:]])
            elif name == 'oblique':
                self.path = np.vstack([line((0, 0), (.8, 1.65))[:-1], line((.8, 1.65), (.8, 4.1))])
            else:
                self.path = line((0, 0), (0, 4.2))
        sdf = ET.parse(HERE/'arena.sdf')
        pose = np.fromstring(sdf.find('.//frame/pose').text, sep=' ')
        pose[2] += .15
        np.testing.assert_allclose(pose, [*MOUNT, 0., np.pi/3, np.pi/2], atol=1e-8)
        for k, (x, y, X, Y) in enumerate(self.boxes):
            model = ET.SubElement(sdf.find('world'), 'model', name=f'wall{k}')
            ET.SubElement(model, 'static').text = 'true'
            ET.SubElement(model, 'pose').text = f'{(x+X)/2} {(y+Y)/2} 1.5 0 0 0'
            link = ET.SubElement(model, 'link', name='wall')
            for kind in ['collision', 'visual']:
                ele = ET.SubElement(link, kind, name='box')
                box = ET.SubElement(ET.SubElement(ele, 'geometry'), 'box')
                ET.SubElement(box, 'size').text = f'{X-x} {Y-y} 3'
        for k, (x, y, X, Y, h) in enumerate(self.low_boxes):
            model = ET.SubElement(sdf.find('world'), 'model', name=f'low{k}')
            ET.SubElement(model, 'static').text = 'true'
            ET.SubElement(model, 'pose').text = f'{(x+X)/2} {(y+Y)/2} {h/2} 0 0 0'
            link = ET.SubElement(model, 'link', name='box')
            for kind in ['collision', 'visual']:
                ele = ET.SubElement(link, kind, name='box')
                box = ET.SubElement(ET.SubElement(ele, 'geometry'), 'box')
                ET.SubElement(box, 'size').text = f'{X-x} {Y-y} {h}'
        if self.dynamic is not None:
            cx, cy = self.dynamic_center(0.0)
            sx, sy, h = self.dynamic['size']
            model = ET.SubElement(sdf.find('world'), 'model', name='dyn0')
            ET.SubElement(model, 'pose').text = f'{cx} {cy} {h/2} 0 0 0'
            link = ET.SubElement(model, 'link', name='body')
            ET.SubElement(link, 'gravity').text = 'false'
            for kind in ['collision', 'visual']:
                ele = ET.SubElement(link, kind, name='box')
                box = ET.SubElement(ET.SubElement(ele, 'geometry'), 'box')
                ET.SubElement(box, 'size').text = f'{sx} {sy} {h}'
        sdf.write(file)

    def dynamic_center(self, t):
        if self.dynamic is None:
            return None
        points = self.dynamic['waypoints']
        if t <= points[0][0]:
            return float(points[0][1]), float(points[0][2])
        if t >= points[-1][0]:
            return float(points[-1][1]), float(points[-1][2])
        for (t0, x0, y0), (t1, x1, y1) in zip(points[:-1], points[1:]):
            if t <= t1:
                ratio = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
                return float(x0 + ratio * (x1 - x0)), float(y0 + ratio * (y1 - y0))
        return float(points[-1][1]), float(points[-1][2])

    def dynamic_pose(self, t):
        if self.dynamic is None:
            return None
        cx, cy = self.dynamic_center(t)
        return cx, cy, float(self.dynamic['size'][2])

    def dynamic_box(self, t):
        if self.dynamic is None:
            return None
        cx, cy = self.dynamic_center(t)
        sx, sy, h = self.dynamic['size']
        return (cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0, float(h))

    def dynamic_distance(self, x, y, t):
        box = self.dynamic_box(t)
        if box is None:
            return float('inf')
        a, b, c, d, _h = box
        return float(np.hypot(x - np.clip(x, a, c), y - np.clip(y, b, d)))

    def distance(self, x, y):
        rects = self.boxes + [b[:4] for b in self.low_boxes]
        return np.minimum.reduce([np.hypot(x-np.clip(x, a, c), y-np.clip(y, b, d))
                                  for a, b, c, d in rects])

    def grid(self, pos):
        r = self.distance(pos[0]+GRID[None, :], pos[1]+GRID[:, None])
        return np.select([r <= .025, r <= .4, r <= .85],
                         [254, 253, 252*np.exp(-4*(r-.4))], 0).astype('u1')

    def _scan_rays(self, states, dt, dx, dy, dz, mount, rng, degraded,
                   noise_scale=1.0, sim_time=0.0, block=None, lines=None):
        # Directions are already expressed in the gimbal/body frame (mount
        # rotation applied by the scan source). mount is the sensor origin in
        # that frame; the robot pose supplies yaw and translation.
        dx = np.asarray(dx, dtype=float)
        dy = np.asarray(dy, dtype=float)
        dz = np.asarray(dz, dtype=float)
        dt = np.asarray(dt, dtype=float)
        if self.lidar_pitch_offset:
            pitch = np.deg2rad(self.lidar_pitch_offset)
            cp, sp = np.cos(pitch), np.sin(pitch)
            dx, dz = cp * dx + sp * dz, -sp * dx + cp * dz
        yaw = np.unwrap(states[:, 3]) + states[:, 7]
        t = dt*1e-9
        stamps = np.arange(11)*.005
        angle = np.interp(t, stamps, yaw)
        px = np.interp(t, stamps, states[:, 1])
        py = np.interp(t, stamps, states[:, 2])
        mount = np.asarray(mount, dtype=float)
        x = px + mount[0]*np.cos(angle) - mount[1]*np.sin(angle)
        y = py + mount[0]*np.sin(angle) + mount[1]*np.cos(angle)
        z0 = float(mount[2])
        u, v = rotate(dx, dy, angle)
        with np.errstate(divide='ignore', invalid='ignore'):
            dist = np.where(dz < 0, -z0/dz, (3-z0)/dz)
            axis = np.full(len(dt), 2)
            for a, b, c, d in self.boxes:
                t1, t2 = (a-x)/u, (c-x)/u
                t3, t4 = (b-y)/v, (d-y)/v
                tx, ty = np.minimum(t1, t2), np.minimum(t3, t4)
                enter = np.maximum(tx, ty)
                leave = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
                hit = (enter > 0) & (enter <= leave) & (enter < dist)
                axis[hit] = (ty > tx)[hit]
                dist[hit] = enter[hit]
            boxes3d = [tuple(b) for b in self.low_boxes]
            dyn_box = self.dynamic_box(sim_time)
            if dyn_box is not None:
                boxes3d.append(dyn_box)
            for a, b, c, d, h in boxes3d:
                with np.errstate(divide='ignore', invalid='ignore'):
                    def slab(origin, direction, lo, hi):
                        safe = np.where(np.abs(direction) < 1e-12,
                                        np.copysign(1e-12, np.where(direction < 0, -1., 1.)),
                                        direction)
                        t1, t2 = (lo-origin)/safe, (hi-origin)/safe
                        return np.minimum(t1, t2), np.maximum(t1, t2)
                    tx0, tx1 = slab(x, u, a, c)
                    ty0, ty1 = slab(y, v, b, d)
                    tz0, tz1 = slab(z0, dz, 0., h)
                    enter = np.maximum.reduce([tx0, ty0, tz0])
                    leave = np.minimum.reduce([tx1, ty1, tz1])
                    hits = (enter > 0) & (enter <= leave) & (enter < dist)
                    choose = np.argmax(np.stack([tx0, ty0, tz0], axis=0), axis=0)
                    axis[hits] = choose[hits]
                    dist[hits] = enter[hits]
        incidence = np.abs(np.choose(axis, [u, v, dz]))
        keep = (dist > .10) & (rng.random(len(dt)) < np.clip(incidence*5, .1, .985))
        if block is not None:
            keep &= ~np.asarray(block, dtype=bool)
        if degraded:
            keep &= (axis == 2) | ((axis == 0) & (u > 0))
        r = dist + rng.normal(size=len(dt))*(.008+.008*(1-incidence))*noise_scale
        xyz = np.stack([dx*r, dy*r, dz*r], axis=1) + mount
        # Floor/ceiling intersections are exactly z=0/3; remove round-off
        # below the base plane so the production z>=0 cylinder check sees them.
        xyz[np.abs(xyz[:, 2]) < 1e-12, 2] = 0.
        valid = keep & (np.linalg.norm(xyz, axis=1) >= .5)
        counts = np.bincount(axis[valid], minlength=3)
        if lines is None:
            lines = np.zeros(len(dt))
        return (dt[keep], xyz[keep], lines[keep]), counts

    def scan(self, states, pattern, rng, degraded, noise_scale=1.0, sim_time=0.0):
        # The archived XYZ directions are already rotated by the SDK. Only
        # remove the old translation, never apply the installation rotation twice.
        dt, dx, dy, dz, lines = pattern
        return self._scan_rays(states, dt, dx, dy, dz, MOUNT, rng, degraded,
                               noise_scale, sim_time, lines=lines)

    def scan_t100(self, states, dirs, block, rng, degraded, noise_scale=1.0,
                  sim_time=0.0, mount=T100_MOUNT):
        """Simulate one T100 scan from cached body-frame ray directions.

        The T100 bench capture is aggregated in 50 ms frames, so all rays are
        evaluated at the end of the same 50 ms window used for the MID360S pair.
        """
        dirs = np.asarray(dirs, dtype=float)
        dt = np.full(len(dirs), 50_000_000.0)
        return self._scan_rays(states, dt, dirs[:, 0], dirs[:, 1], dirs[:, 2],
                               mount, rng, degraded, noise_scale, sim_time,
                               block=block)


def patterns(path, limit=330, offset=10):
    db = sqlite3.connect(Path(path).resolve().as_uri()+'?mode=ro&immutable=1', uri=True)
    sql = """SELECT data FROM messages JOIN topics ON topics.id=messages.topic_id
             WHERE topics.name='/livox/lidar' ORDER BY messages.timestamp LIMIT ? OFFSET ?"""
    for raw, in db.execute(sql, (limit, offset)):
        assert raw[:2] == b'\x00\x01' and raw[16:29] == b'front_mid360\0'
        n, = struct.unpack_from('<I', raw, 52)
        assert len(raw) in (55+n*20, 56+n*20)
        xyz = np.ndarray((n, 3), '<f4', raw, 60, (20, 4)) - [0., .12, .40]
        times = np.ndarray(n, '<u4', raw, 56, (20,))
        r = np.linalg.norm(xyz, axis=1)
        valid = (r > .1) & (times < 50000000)
        rays = xyz[valid]/r[valid, None]
        yield (times[valid], *rays.T, np.frombuffer(raw[74::20], 'u1')[valid])
    db.close()
