import tempfile
import unittest
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from livox_ros_driver2.msg import CustomMsg

from consistency import InnovationGate, PriorFix
from lio import serialize
from scene import CASES, World, rotate


class Checks(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.file = Path(d.name)/'world.sdf'

    def test_clearance(self):
        for case in CASES:
            w = World(case, self.file)
            margin = w.distance(*w.path.T)-.4
            self.assertAlmostEqual(min(margin), .05 if case == 'tight' else .15, places=5)
            self.assertEqual(w.grid(np.zeros(2)).shape, (100, 100))

    def test_rays(self):
        w = World('parallel', self.file)
        pattern = (np.arange(3), np.array([1., 0, 0]), np.array([0., 1, 0]),
                   np.array([0., 0, -1.]), np.zeros(3))
        (_, xyz, _), counts = w.scan(np.zeros((11, 8)), pattern, np.random.default_rng(1), False)
        np.testing.assert_allclose(xyz, [[.55, .15, .42], [0., 5.4, .42], [0., .15, 0]], atol=.02)
        self.assertEqual(list(counts), [1, 1, 0])

    def test_cdr(self):
        data = serialize(([0, 48_000_000], [[1., 2., 3.], [4., 5., 6.]], [1, 2]), 10)
        m = deserialize_message(data, CustomMsg)
        self.assertEqual((m.timebase, m.point_num, len(m.points)), (100500000000, 2, 2))
        self.assertEqual((m.points[1].offset_time, m.points[1].line, m.points[1].z), (48000000, 2, 6.))

    def test_heading(self):
        np.testing.assert_allclose(rotate(1, 0, np.pi/2), [0, 1], atol=1e-12)

    def test_prior_requires_two_directions_and_five_scans(self):
        w = World('plane', self.file)
        matcher = PriorFix(w.boxes)
        side = np.c_[np.full(100, .55), np.linspace(.2, 1.7, 100), np.ones(100)]
        front = np.c_[np.linspace(-2., -.5, 100), np.full(100, 5.4), np.ones(100)]
        origin = np.zeros(2)
        self.assertIsNone(matcher.candidate(side, origin, 0.))
        raw = np.array([0., -.6])
        for i in range(5):
            good = matcher.confirm(np.vstack([side, front]), origin, 0., raw)
            self.assertEqual(good, i == 4)
        np.testing.assert_allclose(matcher.offset, -raw)

    def test_recovery(self):
        g = InnovationGate()
        g.update(0, np.zeros(2), [0, 0], 0)
        out = g.update(.05, np.array([0., .3]), [0, .6], 0)
        np.testing.assert_allclose(out, [0, .03])
        for k in (2, 3, 4):
            self.assertTrue(g.locked)
            g.update(.05*k, np.array([0, .03*k]), [0, .6], 0)
        self.assertFalse(g.locked)


if __name__ == '__main__':
    unittest.main()
