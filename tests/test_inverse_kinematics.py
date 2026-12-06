"""NumPy-only IK regressions using existing synthetic URDF fixture."""
import tempfile
import unittest
from pathlib import Path
import numpy as np
from test_whole_body import fixture
from scripts.whole_body.forward_kinematics import RobotKinematics, rotation
from scripts.whole_body.inverse_kinematics import DampedIK, damped_least_squares, integrate_base
from scripts.whole_body.pose_error import rotation_log, pose_error


class TestIKMath(unittest.TestCase):
    def test_rotation_log(self):
        axis = np.array([1., -2., 3.]); axis /= np.linalg.norm(axis)
        for theta in (0., 1e-9, .4, np.pi - 1e-7, np.pi):
            v = rotation_log(rotation(axis, theta))
            np.testing.assert_allclose(np.linalg.norm(v), theta, atol=1e-9)
            if theta > 0:
                np.testing.assert_allclose(rotation(v / np.linalg.norm(v), np.linalg.norm(v)), rotation(axis, theta), atol=1e-8)

    def test_world_pose_error(self):
        current, target = np.eye(4), np.eye(4)
        current[:3, :3] = rotation([1, 0, 0], .6)
        target[:3, :3] = rotation([0, 0, 1], .3) @ current[:3, :3]
        target[:3, 3] = [1, 2, 3]
        np.testing.assert_allclose(pose_error(current, target), [1, 2, 3, 0, 0, .3], atol=1e-12)
        with self.assertRaises(ValueError):
            rotation_log(np.zeros((3, 3)))

    def test_dls(self):
        rng = np.random.default_rng(2)
        for m, n in ((3, 6), (6, 6), (6, 9)):
            J, v = rng.normal(size=(m, n)), rng.normal(size=m)
            J[-1] = J[0]
            u = damped_least_squares(J, v, .05)
            np.testing.assert_allclose((J.T @ J + .05**2 * np.eye(n)) @ u, J.T @ v, atol=1e-10)
        np.testing.assert_array_equal(damped_least_squares(np.zeros((6, 9)), np.ones(6)), np.zeros(9))
        with self.assertRaises(ValueError):
            damped_least_squares(np.eye(3), np.ones(3), 0.)

    def test_se2(self):
        np.testing.assert_allclose(integrate_base([0, 0, np.pi/2], [1, 0, 0], 2), [0, 2, np.pi/2], atol=1e-12)
        np.testing.assert_allclose(integrate_base([0, 0, 0], [1, 0, 1], np.pi/2), [1, 1, np.pi/2], atol=1e-12)


class TestIK(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        path = Path(tmp.name) / 'robot.urdf'; path.write_text(fixture(spatial=True))
        self.robot = RobotKinematics(path)
        self.solver = DampedIK(self.robot)
        self.q = np.array([.2, -.7, .8, .4, -.5, .3])
        self.base = np.array([.4, -.2, 1.2])

    def test_four_modes(self):
        goal_q = self.q + [.08, -.05, .04, .05, -.03, .07]
        for mobile in (False, True):
            goal_base = self.base + [.1, -.05, .15] if mobile else self.base
            T = self.robot.forward(goal_q, goal_base, .03)
            for target in (T[:3, 3], T):
                with self.subTest(mobile=mobile, shape=target.shape):
                    r = self.solver.solve(self.q, target, self.base, mobile, .03)
                    self.assertTrue(r.converged, r)
                    self.assertLessEqual(r.position_error_m, .001)
                    self.assertLessEqual(r.orientation_error_rad, np.deg2rad(.5))
                    if not mobile:
                        np.testing.assert_array_equal(r.base_pose, self.base)
                    self.assertEqual(r.iterations, len(r.q_history) - 1)

    def test_orientation_only(self):
        T = self.robot.forward(self.q, self.base)
        T[:3, :3] = rotation([0, 0, 1], .05) @ T[:3, :3]
        r = self.solver.solve(self.q, T, self.base, True)
        self.assertTrue(r.converged)

    def test_extended_reach_and_unreachable(self):
        target = np.array([1.8, -.2, .35])
        a = self.solver.solve(self.q, target, self.base, False)
        b = self.solver.solve(self.q, target, self.base, True)
        self.assertFalse(a.converged)
        self.assertTrue(b.converged)
        self.assertGreater(np.linalg.norm(b.base_pose[:2] - self.base[:2]), .2)
        self.assertTrue(np.isfinite(a.q_history).all())

    def test_limits_and_speed(self):
        limits = np.column_stack((self.q - .01, self.q + .01))
        solver = DampedIK(self.robot, joint_limits=limits, max_arm_speed=.1, max_base_speed=.2, max_yaw_speed=.3)
        target = self.robot.forward(self.q, self.base)[:3, 3] + [1, 0, 0]
        u = solver.differential_step(self.q, self.base, target, True)
        self.assertLessEqual(np.max(np.abs(u[3:])), .1 + 1e-12)
        self.assertLessEqual(np.linalg.norm(u[:2]), .2 + 1e-12)
        self.assertLessEqual(abs(u[2]), .3 + 1e-12)
        r = solver.solve(self.q, target, self.base)
        self.assertTrue(np.all(r.q_history >= limits[:, 0]))
        self.assertTrue(np.all(r.q_history <= limits[:, 1]))
        self.assertFalse(r.converged)
        with self.assertRaises(ValueError):
            solver.solve(self.q + 1, target, self.base)

    def test_exact_target(self):
        r = self.solver.solve(self.q, self.robot.forward(self.q, self.base), self.base)
        self.assertTrue(r.converged)
        self.assertEqual(r.iterations, 0)


if __name__ == '__main__':
    unittest.main()
