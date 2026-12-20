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
            if case == 'obstacle':
                self.assertLess(min(margin), 0.)
            else:
                self.assertAlmostEqual(min(margin), .05 if case == 'tight' else .15, places=5)
            self.assertEqual(w.grid(np.zeros(2)).shape, (100, 100))

    def test_rays(self):
        w = World('parallel', self.file)
        pattern = (np.arange(3), np.array([1., 0, 0]), np.array([0., 1, 0]),
                   np.array([0., 0, -1.]), np.zeros(3))
        (_, xyz, _), counts = w.scan(np.zeros((11, 8)), pattern, np.random.default_rng(1), False)
        np.testing.assert_allclose(xyz, [[.55, .15, .42], [0., 5.4, .42], [0., .15, 0]], atol=.02)
        self.assertEqual(list(counts), [1, 1, 0])

    def test_t100_scan_uses_mount_and_block_mask(self):
        w = World('open', self.file)
        states = np.zeros((11, 8))
        dirs = np.array([[0.9, 0., -np.sqrt(1. - .81)], [1., 0., 0.], [0., 1., 0.]])
        block = np.array([False, False, True])
        (_, xyz, _), _ = w.scan_t100(states, dirs, block,
                                     np.random.default_rng(3), False, 0.0)
        self.assertEqual(len(xyz), 2)
        # Horizontal +X ray starts at the T100 mount (-36, -149, 330 mm) and
        # reaches the east wall at x=6.0; the blocked +Y ray is removed.
        np.testing.assert_allclose(xyz[1], [6.0, -.14911038, .32979172], atol=.03)
        self.assertAlmostEqual(float(xyz[0, 2]), 0.0, delta=.02)
        # Floor hit keeps the ray direction from the T100 mount origin.
        self.assertGreater(float(xyz[0, 0]), .5)
        self.assertAlmostEqual(float(xyz[0, 1]), -.14911038, delta=.02)

    def test_load_t100_cache_offsets(self):
        from scene import load_t100_cache
        with tempfile.TemporaryDirectory() as d:
            np.savez(Path(d) / 'full.npz',
                     dirs=np.array([[1., 0., 0.], [0., 1., 0.],
                                    [0., 0., 1.], [0., 0., -1.]], dtype='f4'),
                     offset=np.array([0, 2, 4]),
                     block=np.array([0, 1, 0, 0], dtype='u1'))
            cache = load_t100_cache(d, 'full')
            self.assertEqual(cache['frames'], 2)
            self.assertEqual(len(cache['dirs']), 4)
            self.assertTrue(bool(cache['block'][1]))
            with self.assertRaises(FileNotFoundError):
                load_t100_cache(d, 'missing')

    def test_chain_scene_offsets(self):
        w = World('chain_obstacle', self.file)
        self.assertLess(min(w.distance(*w.path.T)-.4), 0.)
        o = World('chain_outer', self.file)
        self.assertAlmostEqual(min(o.distance(*o.path.T)-.4), .15, places=5)
        self.assertAlmostEqual(abs(o.path[-1][0]-(-2.32)) < .05, True)

    def test_low_obstacle_is_3d_and_obstacle_lane_is_clear(self):
        w = World('low', self.file)
        self.assertEqual(len(w.low_boxes), 1)
        self.assertGreaterEqual(min(w.distance(*w.path.T)-.4), .15-1e-9)
        # A downward ray over the low box must hit its 80 mm top, not the floor.
        low = w.low_boxes[0]
        pattern = (np.array([0]), np.array([0.]), np.array([0.]), np.array([-1.]), np.zeros(1))
        # Place the chassis so the lidar origin is over the box top.
        s = np.zeros((11, 8))
        s[:, 1] = (low[0] + low[2]) / 2
        s[:, 2] = (low[1] + low[3]) / 2 - .15
        (_, xyz, _), _ = w.scan(s, pattern, np.random.default_rng(2), False)
        self.assertAlmostEqual(float(xyz[0, 2]), low[4], delta=.03)
        o = World('obstacle', self.file)
        self.assertLess(min(o.distance(*o.path.T)-.4), 0.)
        self.assertTrue(any(.25 <= a < c <= .75 and 1.4 <= b < d <= 1.9 for a, b, c, d in o.boxes))

    def test_dynamic_box_intersects_scan_and_distance(self):
        w = World('open', self.file, dynamic={
            'waypoints': [(0.0, -3.0, 2.0), (6.0, 3.0, 2.0)],
            'size': (0.6, 0.6, 0.9),
        })
        pattern = (np.zeros(50), np.zeros(50), np.ones(50),
                   np.zeros(50), np.zeros(50))
        states = np.zeros((11, 8))
        (_, xyz, _), _ = w.scan(states, pattern, np.random.default_rng(4),
                                False, 0.0, sim_time=3.0)
        self.assertTrue(len(xyz) > 0)
        np.testing.assert_allclose(xyz[:, 1], 1.7, atol=.03)
        self.assertLess(w.dynamic_distance(0.0, 1.0, 3.0), 1.1)
        self.assertGreater(w.dynamic_distance(0.0, 1.0, 0.0), 1.9)

    def test_dynamic_trace_fields_summary(self):
        from full_chain_lab import summarize_dynamic
        rows = [{'dynamic_clearance_m': 1.0}, {'dynamic_clearance_m': 0.12},
                {'dynamic_clearance_m': 0.5}]
        out = summarize_dynamic(rows, min_clearance_limit=0.10)
        self.assertEqual(out['min_dynamic_clearance_m'], 0.12)
        self.assertTrue(out['dynamic_pass'])
        bad = summarize_dynamic(rows + [{'dynamic_clearance_m': 0.04}], 0.10)
        self.assertFalse(bad['dynamic_pass'])

    def test_release_profile_parameters(self):
        import tempfile
        import yaml
        from full_chain_lab import build_params
        with tempfile.TemporaryDirectory() as d:
            p = build_params(Path(d), -0.35, nav_profile='release', linear_limit=0.40)
            cfg = yaml.safe_load(p.read_text())
            fp = cfg['controller_server']['ros__parameters']['FollowPath']
            self.assertEqual((fp['time_steps'], fp['batch_size']), (30, 600))
            self.assertEqual((fp['vx_max'], fp['vy_max']), (0.40, 0.40))
            vs = cfg['velocity_smoother']['ros__parameters']
            self.assertEqual(vs['max_velocity'][:2], [0.40, 0.40])
            fv = cfg['fake_vel_transform']['ros__parameters']
            self.assertEqual(fv['input_cmd_vel_topic'], 'cmd_vel_nav2_result')
            self.assertEqual(fv['output_cmd_vel_topic'], '/cmd_vel_raw')
            p2 = build_params(Path(d), -0.35, nav_profile='release',
                              linear_limit=0.40, use_speed_limiter=True)
            cfg2 = yaml.safe_load(p2.read_text())
            self.assertEqual(
                cfg2['fake_vel_transform']['ros__parameters']['input_cmd_vel_topic'],
                'cmd_vel_speed_limited')

    def test_localization_map_params(self):
        import tempfile
        import yaml
        from full_chain_lab import build_params
        with tempfile.TemporaryDirectory() as d:
            map_yaml = Path(d) / 'open_map.yaml'
            map_yaml.write_text('image: open_map.pgm\n')
            p = build_params(Path(d), -0.35, nav_profile='release',
                             localization_map=map_yaml)
            cfg = yaml.safe_load(p.read_text())
            grid = cfg['global_costmap']['global_costmap']['ros__parameters']
            self.assertEqual(grid['static_layer']['map_topic'], '/map')
            self.assertEqual(cfg['map_server']['ros__parameters']['yaml_filename'],
                             str(map_yaml))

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


def test_speed_jump_metrics_include_start_and_stop(tmp_path):
    from speed_eval import speed_jump_metrics
    path = tmp_path / 'trace.csv'
    path.write_text('cmd_lim_speed\n0\n0.1\n0.3\n0\n')
    result = speed_jump_metrics(path)
    assert result['cmd_lim_samples'] == 4
    assert result['cmd_lim_jumps_gt_0p1'] == 2
    assert np.isclose(result['cmd_lim_jump_p95_mps'], .2)
    assert result['cmd_lim_jump_max_mps'] == .3
