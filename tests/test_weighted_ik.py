"""Weighted DLS mathematics and integration regressions (NumPy only)."""
import tempfile
import unittest
from pathlib import Path
import numpy as np
from test_whole_body import fixture
from scripts.whole_body.forward_kinematics import RobotKinematics
from scripts.whole_body.inverse_kinematics import DampedIK, damped_least_squares, weighted_damped_least_squares
from scripts.whole_body.ik_weights import control_weights, motion_metrics, PRESETS


class TestWeightedMath(unittest.TestCase):
    def test_normal_equations(self):
        rng = np.random.default_rng(42)
        for m, n in ((3, 6), (6, 6), (3, 9), (6, 9)):
            J, v = rng.normal(size=(m, n)), rng.normal(size=m)
            J[-1] = J[0]
            w = np.exp(rng.uniform(-2, 4, n))
            u = weighted_damped_least_squares(J, v, .05, w)
            np.testing.assert_allclose((J.T @ J + .05**2 * np.diag(w)) @ u, J.T @ v, atol=1e-10)

    def test_identity_exact(self):
        rng = np.random.default_rng(9)
        J, v = rng.normal(size=(6, 9)), rng.normal(size=6)
        np.testing.assert_array_equal(weighted_damped_least_squares(J, v, weights=np.ones(9)), damped_least_squares(J, v))

    def test_redundant_scalar_preference(self):
        u = weighted_damped_least_squares(np.ones((1, 2)), np.ones(1), weights=[25, 1])
        self.assertAlmostEqual(u[1]/u[0], 25.)

    def test_normalization_and_overrides(self):
        np.testing.assert_array_equal(control_weights(), np.ones(9))
        np.testing.assert_array_equal(control_weights('balanced'), [4, 4, 1, 1, 1, 1, 1, 1, 1])
        np.testing.assert_array_equal(control_weights('arm-preferred', base_weights=[2, 3, 5])[:3], [8, 12, 5])
        np.testing.assert_array_equal(control_weights('base-preferred')[3:], np.full(6, 25.))

    def test_invalid(self):
        for w in ([1], [1, 0], [1, -1], [1, np.nan], [1, np.inf]):
            with self.assertRaises(ValueError):
                weighted_damped_least_squares(np.eye(2), np.ones(2), weights=w)
        with self.assertRaises(ValueError):
            control_weights('unknown')
        with self.assertRaises(ValueError):
            control_weights('balanced', speed_scales=np.zeros(9))


class TestWeightedIK(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        path = Path(tmp.name) / 'robot.urdf'; path.write_text(fixture(spatial=True))
        self.robot = RobotKinematics(path)
        self.q = np.array([.2, -.7, .8, .4, -.5, .3])
        self.base = np.array([.4, -.2, 1.2])

    def test_preset_pose_convergence(self):
        T = self.robot.forward(self.q, self.base)
        T[:3, 3] += [.025, .02, 0.]
        results = {}
        for p in PRESETS:
            result = DampedIK(self.robot, weights=control_weights(p)).solve(self.q, T, self.base, True)
            self.assertTrue(result.converged, p)
            results[p] = motion_metrics(result)
        self.assertLess(results['arm-preferred']['base_path_m'], results['base-preferred']['base_path_m'])
        self.assertGreater(results['arm-preferred']['arm_travel_rad'], results['base-preferred']['arm_travel_rad'])

    def test_fixed_base_slices_weights(self):
        T = self.robot.forward(self.q + .02, self.base)
        a = DampedIK(self.robot, weights=np.ones(9))
        b = DampedIK(self.robot, weights=np.r_[np.full(3, 100.), np.ones(6)])
        np.testing.assert_array_equal(a.differential_step(self.q, self.base, T), b.differential_step(self.q, self.base, T))

    def test_speed_limits(self):
        T = self.robot.forward(self.q, self.base)
        T[:3, 3] += [2, -1, -.5]
        for p in PRESETS:
            s = DampedIK(self.robot, weights=control_weights(p))
            u = s.differential_step(self.q, self.base, T, True)
            self.assertLessEqual(np.linalg.norm(u[:2]), s.max_base_speed + 1e-12)
            self.assertLessEqual(abs(u[2]), s.max_yaw_speed + 1e-12)
            self.assertLessEqual(np.max(np.abs(u[3:])), s.max_arm_speed + 1e-12)


if __name__ == '__main__':
    unittest.main()
