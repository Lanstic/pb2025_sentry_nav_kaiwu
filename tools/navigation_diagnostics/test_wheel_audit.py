import math
import unittest

import numpy as np
from wheel_audit import advance, lattice, projected_xy


class WheelAudit(unittest.TestCase):
    def test_diagonal(self):
        # A unit X translation projects to +/- cos(45 degrees) at the wheels.
        s = 1 / math.sqrt(2)
        self.assertTrue(np.allclose(projected_xy(-s, s, s, -s), (1, 0)))
        self.assertTrue(np.allclose(projected_xy(-s, -s, s, s), (0, 1)))
        self.assertTrue(np.allclose(projected_xy(-s, -s, -s, -s), (0, 0)))

    def test_frame_change_and_scale(self):
        t = np.arange(0, 1.01, .02)
        w = np.column_stack([t, np.ones_like(t), 0*t, 0*t+math.pi/2])
        x, y, yaw = advance(w, 0., 1., math.sqrt(2))
        self.assertAlmostEqual(x, math.sqrt(2)*2/math.pi, places=4)
        self.assertAlmostEqual(y, x)
        self.assertAlmostEqual(yaw, math.pi/2)

    def test_bounds_and_gaps(self):
        for t in ([0., .1], [0., 0.], [.01, .02], [0., math.nan]):
            with self.assertRaises(ValueError):
                advance(np.column_stack([t, np.zeros((2, 3))]), 0., .02)

    def test_lattice(self):
        q = .0004158097489034945 / 4
        values = np.arange(0, 80)*q/.45
        self.assertEqual(lattice(values, .45), (79, 79))
        self.assertLess(lattice(values, .223)[0], 5)
