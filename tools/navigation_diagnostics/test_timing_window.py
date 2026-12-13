import unittest
from timing_window import compare

class TestWindow(unittest.TestCase):
    def test_unknown_callback(self):
        result = compare([(1., 1.05)], [], 1.1)
        self.assertEqual(result, [(-100., -50., '', 50., '')])

    def test_clocks(self):
        result = compare([(1., 1.05)], [(1.10, 1., 0.)], 1.1)
        self.assertEqual(result, [(-100., -50., 0., 50., 50.)])

    def test_dropped_frame(self):
        result = compare([(1., 1.05), (1.05, 1.08)], [(1.10, 1.05)], 1.1)
        self.assertEqual(result[0][2], '')
        self.assertEqual(result[1][-1], 20.)
