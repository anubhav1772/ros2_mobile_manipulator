"""Constrained IK regression tests; run native OSQP tests when installed."""
import importlib.util
import unittest
import tempfile
from pathlib import Path
import numpy as np
from scripts.whole_body.motion_constraints import LinearConstraints, motion_constraints
from scripts.whole_body.qp_inverse_kinematics import QPIK, solve_qp
from scripts.whole_body.inverse_kinematics import weighted_damped_least_squares
from scripts.whole_body.forward_kinematics import RobotKinematics
from scripts.whole_body.validate_qp_ik import audit_history
from scripts.mecanum.kinematics import MecanumKinematics
from test_whole_body import fixture


class TestMotionConstraints(unittest.TestCase):
    def test_arm_bounds(self):
        q = np.array([.99, -.99, 0., 0., 0., 0.])
        c = motion_constraints(q, np.tile([-1., 1.], (6, 1)), .05, False)
        np.testing.assert_allclose(c.upper, [.2, 1, 1, 1, 1, 1])
        np.testing.assert_allclose(c.lower, [-1, -.2, -1, -1, -1, -1])

    def test_polygon_and_wheels(self):
        c = motion_constraints(np.zeros(6), np.tile([-1., 1.], (6, 1)), .05)
        self.assertGreater(c.violation([.5,.5,0,0,0,0,0,0,0]), 0.)
        np.testing.assert_allclose(c.A[-4:, :3], MecanumKinematics().inverse_matrix)
        self.assertEqual(c.violation(np.zeros(9)), 0.)

    def test_invalid_inputs(self):
        for kw in ({'dt': 0.}, {'max_wheel_speed': -1.}, {'polygon_sides': 5}):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                motion_constraints(np.zeros(6), np.tile([-1., 1.], (6, 1)), **({'dt': .05} | kw))


class SolverChecks:
    def test_inactive_constraints(self):
        rng = np.random.default_rng(3)
        J, v = rng.normal(size=(6,9)), rng.normal(size=6)*.01
        weights = np.arange(1,10.)
        c = LinearConstraints(np.eye(9), np.full(9,-10.), np.full(9,10.))
        out = solve_qp(J,v,c,weights=weights,backend=self.backend)
        self.assertTrue(out.solved, out.status)
        np.testing.assert_allclose(out.velocity, weighted_damped_least_squares(J,v,weights=weights), atol=1e-6, rtol=0)

    def test_active_limits(self):
        q = np.r_[.99, np.zeros(5)]
        c = motion_constraints(q, np.tile([-1.,1.],(6,1)), .05, max_wheel_speed=2.)
        out = solve_qp(np.eye(9),np.array([1.,1.,2.,3.,2.,0.,0.,0.,0.]),c,backend=self.backend)
        self.assertTrue(out.solved, out.status)
        self.assertLessEqual(c.violation(out.velocity),1e-6)
        self.assertAlmostEqual(out.velocity[3],.2,places=6)
        self.assertAlmostEqual(out.velocity[4],1.,places=6)
        self.assertAlmostEqual(np.max(np.abs(MecanumKinematics().inverse(out.velocity[:3]))),2.,places=5)

    def test_infeasible(self):
        c = LinearConstraints(np.ones((2,1)), [1., -np.inf], [np.inf, 0.])
        out = solve_qp(np.ones((1,1)),[0.],c,backend=self.backend)
        self.assertFalse(out.solved)
        self.assertEqual(out.status,'primal_infeasible')
        self.assertIsNone(out.velocity)
        bad = LinearConstraints(np.ones((1,1)),[1.],[0.])
        self.assertFalse(solve_qp(np.ones((1,1)),[0.],bad,backend=self.backend).solved)

    def test_equality_and_singularity(self):
        c = LinearConstraints(np.eye(2),[.1,-1.],[.1,1.])
        out = solve_qp(np.zeros((1,2)),[1.],c,backend=self.backend)
        self.assertTrue(out.solved, out.status)
        np.testing.assert_allclose(out.velocity,[.1,0.],atol=1e-6)

    def test_extra_constraint(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'robot.urdf'; path.write_text(fixture(spatial=True))
            robot=RobotKinematics(path); solver=QPIK(robot,backend=self.backend)
            q=np.zeros(6); base=np.zeros(3)
            target=robot.forward(q,base); target[:3,3]+=[.1,.1,0.]
            extra=LinearConstraints(np.eye(9)[:1], [2.], [np.inf])
            out=solver.differential_step(q,base,target,True,extra=extra)
            self.assertFalse(out.solved)

    def test_trajectory(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'robot.urdf'; path.write_text(fixture(spatial=True))
            robot=RobotKinematics(path); solver=QPIK(robot,backend=self.backend,max_wheel_speed=2.)
            q=np.array([.3,-.4,.2,.5,-.6,.4]); base=np.array([.1,.2,.6])
            for mobile in (False,True):
                target=robot.forward(q+.05,base + ([.2,-.1,.1] if mobile else np.zeros(3)))
                result=solver.solve(q,target,base,mobile)
                self.assertTrue(result.converged,result.status)
                self.assertTrue(audit_history(solver,result,mobile)['passed'])
                if not mobile:
                    np.testing.assert_allclose(result.base_history,np.broadcast_to(base,result.base_history.shape))


class TestScipyQP(SolverChecks, unittest.TestCase):
    backend='scipy'


@unittest.skipUnless(importlib.util.find_spec('osqp'), 'OSQP not installed')
class TestOSQP(SolverChecks, unittest.TestCase):
    backend='osqp'


if __name__ == '__main__':
    unittest.main()
