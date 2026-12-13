"""Simulation-only wheel/LIO disagreement check. No knowledge of the test event."""
import numpy as np
from scene import rotate


class InnovationGate:
    def __init__(self):
        self.previous = None
        self.position = None
        self.locked = False
        self.good = 0
        self.innovation = 0.

    def update(self, stamp, lidar, wheel_xy, chassis_angle):
        if self.previous is None:
            self.position = lidar.copy()
        else:
            predicted = self.position + (stamp-self.previous)*np.array(
                rotate(*wheel_xy, chassis_angle))
            self.innovation = np.linalg.norm(predicted-lidar)
            # Track slowly enough to expose a sustained bias, with hysteresis.
            if self.innovation > .035:
                self.locked = True
            self.good = self.good+1 if self.innovation < .020 else 0
            if self.good >= 3:
                self.locked = False
            self.position = predicted if self.locked else predicted+.10*(lidar-predicted)
        self.previous = stamp
        return self.position


class PriorFix:
    """Translation-only correction in a known, axis-aligned prior. No hit labels."""
    def __init__(self, boxes):
        self.boxes = boxes
        self.proposals = []
        self.offset = np.zeros(2)
        self.fixes = 0

    def candidate(self, points, seed, yaw):
        points = points[(points[:, 2] > .15) & (points[:, 2] < 2.5)]
        x, y = rotate(points[:, 0], points[:, 1], yaw)
        x, y = x+seed[0], y+seed[1]
        shifts = []
        for axis in (0, 1):
            normals, along = (x, y) if axis == 0 else (y, x)
            residual = np.full(len(x), np.inf)
            for box in self.boxes:
                lo, hi = box[axis], box[axis+2]
                if lo <= seed[axis] <= hi:
                    continue
                face = lo if seed[axis] < lo else hi
                hit = (along > box[1-axis]+.10) & (along < box[3-axis]-.10)
                delta = face-normals
                use = hit & (np.abs(delta) < np.abs(residual))
                residual[use] = delta[use]
            match = np.abs(residual) < .09
            if match.sum() < 80 or np.ptp(along[match]) < .45:
                return None
            center = np.median(residual[match])
            if abs(center) > .05 or np.median(abs(residual[match]-center)) > .025:
                return None
            shifts.append(center)
        return seed+np.array(shifts)

    def confirm(self, points, seed, yaw, raw):
        fix = self.candidate(points, seed, yaw)
        if fix is None:
            self.proposals.clear()
            return False
        self.proposals.append(fix-raw)
        self.proposals = self.proposals[-5:]
        if len(self.proposals) < 5 or np.max(np.ptp(self.proposals, axis=0)) > .025:
            return False
        self.offset = np.median(self.proposals, axis=0)
        self.fixes += 1
        self.proposals.clear()
        return True
