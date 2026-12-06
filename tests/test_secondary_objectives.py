import importlib.util
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from scripts.whole_body.secondary_objectives import SecondarySettings, arm_metrics, manipulability_gradient, secondary_rows, refine_command
from scripts.whole_body.qp_inverse_kinematics import solve_qp, QPStep
from scripts.whole_body.motion_constraints import LinearConstraints
from scripts.whole_body.dynamic_cartesian_controller import CartesianSettings, DynamicCartesianController
from scripts.whole_body.ik_weights import control_weights
from scripts.mecanum.kinematics import MecanumKinematics


class SecondaryTests(unittest.TestCase):
    def fixture(self):
        J = np.column_stack((np.eye(6)[:, :3], np.eye(6)))
        c = LinearConstraints(np.eye(9), np.full(9, -.5), np.full(9, .5))
        return J, c

    def verify_refinement(self, backend):
        J, c = self.fixture()
        u0 = solve_qp(J, np.zeros(6), c, backend=backend)
        cfg = SecondarySettings(posture_weight=.2, nominal=(.4, .3, .2, 0., 0., 0.))
        rows, targets = secondary_rows(None, np.zeros(6), cfg, .3)
        u1, status, delta = refine_command(J, u0, c, rows, targets, .05, np.ones(9), backend)
        self.assertEqual(status, 'refined')
        self.assertLessEqual(delta, 1e-7)
        self.assertLessEqual(c.violation(u1.velocity), 1e-7)
        self.assertGreater(u1.velocity[3], .1)
        np.testing.assert_allclose(J@u1.velocity, J@u0.velocity, atol=1e-7)
        self.assertLess(np.linalg.norm(rows@u1.velocity-targets), np.linalg.norm(rows@u0.velocity-targets))

    def test_posture_preserves_primary(self):
        self.verify_refinement('scipy')

    @unittest.skipUnless(importlib.util.find_spec('osqp'), 'OSQP unavailable')
    def test_osqp(self):
        self.verify_refinement('osqp')

    def test_disabled_identity(self):
        J, c = self.fixture()
        p = solve_qp(J, np.ones(6)*.1, c, backend='scipy')
        r, t = secondary_rows(None, np.zeros(6), SecondarySettings(), .3)
        result, status, _ = refine_command(J, p, c, r, t, .05, np.ones(9), 'scipy')
        self.assertIs(result, p)
        self.assertEqual(status, 'disabled')

    def test_active_extra_constraint(self):
        J, c = self.fixture()
        # A collision-style bound forbids the desired positive arm velocity.
        A = np.zeros((1, 9)); A[0, 3] = 1.
        c = c.append(LinearConstraints(A, np.array([-np.inf]), np.array([0.])))
        p = solve_qp(J, np.zeros(6), c, backend='scipy')
        r, t = secondary_rows(None, np.zeros(6), SecondarySettings(posture_weight=.2, nominal=(.4, .3, 0., 0., 0., 0.)), .3)
        result, status, _ = refine_command(J, p, c, r, t, .05, np.ones(9), 'scipy')
        self.assertEqual(status, 'refined')
        self.assertLessEqual(result.velocity[3], 1e-7)
        self.assertGreater(result.velocity[4], .05)
        self.assertLessEqual(c.violation(result.velocity), 1e-7)

    def test_rank_deficient_primary(self):
        J, c = self.fixture(); J[-1] = J[0]
        p = solve_qp(J, np.zeros(6), c, backend='scipy')
        r, t = secondary_rows(None, np.zeros(6), SecondarySettings(posture_weight=.2), .3)
        result, status, delta = refine_command(J, p, c, r, t, .05, np.ones(9), 'scipy')
        self.assertEqual(status, 'refined')
        self.assertLessEqual(delta, 1e-7)
        self.assertLessEqual(c.violation(result.velocity), 1e-7)

    def test_fallback(self):
        J, c = self.fixture()
        p = solve_qp(J, np.zeros(6), c, backend='scipy')
        with patch('scripts.whole_body.secondary_objectives.solve_qp', return_value=QPStep(None, 'failure', None)):
            r, status, _ = refine_command(J, p, c, np.eye(9), np.ones(9), .05, np.ones(9), 'scipy')
        self.assertIs(r, p)
        self.assertEqual(status, 'fallback_failure')

    def test_manipulability_gradient(self):
        # Analytically differentiable diagonal Jacobian, including a singular axis.
        q = np.array([0., .2, .3, .4, .5, .6]); eps = 1e-4
        scale = np.r_[np.ones(3), np.full(3, .3)]
        with patch('scripts.whole_body.secondary_objectives.arm_jacobian', side_effect=lambda robot, q: np.diag(q)):
            m, sigma = arm_metrics(None, q, .3, eps)
            g = manipulability_gradient(None, q, .3, eps, 1e-5)
            np.testing.assert_allclose(g, scale**2*q/(scale**2*q*q+eps), atol=1e-7, rtol=1e-6)
            self.assertTrue(np.isfinite(m)); self.assertEqual(sigma, 0.)
            r, t = secondary_rows(None, q, SecondarySettings(manipulability_weight=.1), .3)
            self.assertLessEqual(np.linalg.norm(t), np.sqrt(.1)*.25+1e-12)
            self.assertEqual(r.shape, (6, 9))

    def test_controller_integration(self):
        J, _ = self.fixture()
        c = DynamicCartesianController.__new__(DynamicCartesianController)
        c.settings = CartesianSettings(backend='scipy', secondary=SecondarySettings(posture_weight=.2, nominal=(.4, .3, 0., 0., 0., 0.)))
        c.limits = np.tile([-2., 2.], (6, 1)); c.weights = control_weights('balanced')
        c.scale = np.r_[np.ones(3), np.full(3, .3)]; c.q_ref = np.zeros(7)
        c.kin = SimpleNamespace(robot=None, pose=lambda: np.eye(4), jacobian=lambda st: J)
        c.runtime = SimpleNamespace(drive=SimpleNamespace(max_wheel_speed=12., kin=MecanumKinematics()))
        cmd = c.command(dict(q=np.zeros(7)), np.eye(4))
        self.assertEqual(cmd.secondary_status, 'refined')
        self.assertLessEqual(cmd.primary_twist_change, 1e-7)
        self.assertGreater(cmd.velocity[3], .05)
        np.testing.assert_allclose(J@cmd.velocity, 0., atol=1e-7)

    def test_bad_settings(self):
        with self.assertRaises(ValueError): SecondarySettings(posture_weight=-1.)
        with self.assertRaises(ValueError): SecondarySettings(epsilon=0.)
        with self.assertRaises(ValueError): SecondarySettings(nominal=(1.,))


if __name__ == '__main__': unittest.main()
