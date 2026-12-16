import math
import unittest

from chassis_observer import ChassisEstimator, FIELDS, snapshot_array, wrap


class ChassisObserverTest(unittest.TestCase):
    def test_gimbal_holds_world_yaw_while_chassis_spins(self):
        estimator = ChassisEstimator(alpha=1.0)
        estimator.update_joint(0.0, 0.0, 0.0)
        t = 0.0
        for step in range(1, 151):  # 3 s at 50 Hz, crossing the +/-pi wrap several times
            t = step * 0.02
            joint = wrap(-3.0 * t)
            estimator.update_joint(t, 0.0, joint)
        self.assertAlmostEqual(estimator.chassis_yaw_rate, 3.0, places=2)
        self.assertAlmostEqual(estimator.gimbal_yaw_rate, 0.0, places=2)
        self.assertAlmostEqual(estimator.joint_yaw_rate, -3.0, places=2)

    def test_chassis_fixed_gimbal_moves(self):
        estimator = ChassisEstimator(alpha=1.0)
        for step in range(0, 51):
            t = step * 0.02
            angle = wrap(2.0 * t)
            estimator.update_joint(t, angle, angle)
        self.assertAlmostEqual(estimator.chassis_yaw_rate, 0.0, places=2)
        self.assertAlmostEqual(estimator.gimbal_yaw_rate, 2.0, places=2)
        self.assertAlmostEqual(estimator.joint_yaw_rate, 2.0, places=2)

    def test_gap_does_not_spike_rate(self):
        estimator = ChassisEstimator(alpha=1.0)
        estimator.update_joint(0.0, 0.2, 0.1)
        estimator.update_joint(0.02, 0.26, 0.1)
        self.assertAlmostEqual(estimator.chassis_yaw_rate, 3.0, places=2)
        estimator.update_joint(1.0, 0.2, 0.1)
        self.assertEqual(estimator.chassis_yaw_rate, 0.0)
        self.assertEqual(estimator.gimbal_yaw_rate, 0.0)
        self.assertEqual(estimator.joint_yaw_rate, 0.0)

    def test_snapshot_and_array_layout(self):
        estimator = ChassisEstimator()
        estimator.update_joint(1.0, 0.4, 0.1)
        estimator.update_motion(0.1, -0.2, 2.5)
        estimator.update_cmd(3.0)
        estimator.update_tracking(2)
        snapshot = estimator.snapshot(1.25)
        self.assertAlmostEqual(snapshot['chassis_yaw'], 0.3)
        self.assertAlmostEqual(snapshot['age_ms'], 250.0)
        self.assertEqual(snapshot['tracking_request'], 2)
        values = snapshot_array(snapshot)
        self.assertEqual(len(values), len(FIELDS))
        self.assertAlmostEqual(values[FIELDS.index('chassis_yaw')], 0.3)
        self.assertAlmostEqual(values[FIELDS.index('wheel_wz')], 2.5)
        self.assertAlmostEqual(values[FIELDS.index('cmd_wz')], 3.0)
        empty = ChassisEstimator().snapshot(1.0)
        self.assertTrue(math.isnan(snapshot_array(empty)[FIELDS.index('chassis_yaw')]))
        self.assertIsNone(empty['age_ms'])


if __name__ == '__main__':
    unittest.main()
