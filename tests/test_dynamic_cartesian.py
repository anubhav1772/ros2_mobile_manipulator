import unittest
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from scripts.whole_body.dynamic_cartesian_controller import CartesianSettings, DynamicCartesianController, native_velocity_basis, reference_window, reference_constraints
from scripts.whole_body.motion_constraints import LinearConstraints
from scripts.whole_body.ik_weights import control_weights
from scripts.mecanum.kinematics import MecanumKinematics
from scripts.whole_body.validate_dynamic_cartesian import json_default
import json


class DynamicCartesianTests(unittest.TestCase):
    def test_basis_upright(self):
        yaw = .6
        R = Rotation.from_euler('z', yaw).as_matrix()
        B = native_velocity_basis(23, 0, np.arange(10, 16), R, yaw)
        np.testing.assert_allclose(B[:2, :2], R[:2, :2])
        np.testing.assert_allclose(B[3:6, 2], [0., 0., 1.])
        np.testing.assert_allclose(B[10:16, 3:], np.eye(6))
        np.testing.assert_allclose(B[16:], 0.)

    def test_basis_tilted(self):
        yaw = .4
        R = Rotation.from_euler('ZYX', [yaw, .08, -.06]).as_matrix()
        B = native_velocity_basis(23, 0, np.arange(6, 12), R, yaw)
        np.testing.assert_allclose(R @ B[3:6, 2], [0., 0., 1.], atol=1e-15)
        self.assertGreater(abs(B[3, 2]), .01)

    def test_reference_window(self):
        limits = np.tile([-1., 1.], (6, 1))
        q = np.array([.98, -.98, 0., 0., 0., 0.])
        start, lo, hi = reference_window(q, np.array([1.1, -1.1, .5, -.5, 0., 0.]), limits, .06)
        np.testing.assert_allclose(start, [1., -1., .06, -.06, 0., 0.])
        c = reference_constraints(start, lo, hi, .02)
        self.assertEqual(c.violation(np.zeros(9)), 0.)
        self.assertGreater(c.violation(np.r_[np.zeros(3), 1., 0., 0., 0., 0., 0.]), 0.)

    def fixture(self):
        c = DynamicCartesianController.__new__(DynamicCartesianController)
        c.settings = CartesianSettings(backend='scipy')
        c.limits = np.tile([-2., 2.], (6, 1))
        c.weights = control_weights('balanced')
        c.scale = np.r_[np.ones(3), np.full(3, .3)]
        c.q_ref = np.zeros(7)
        J = np.column_stack((np.eye(6)[:, :3], np.eye(6)))
        c.kin = SimpleNamespace(pose=lambda: np.eye(4), jacobian=lambda st: J)
        c.runtime = SimpleNamespace(drive=SimpleNamespace(max_wheel_speed=12., kin=MecanumKinematics()))
        return c, dict(q=np.zeros(7))

    def test_qp_limits_and_fixed_base(self):
        c, st = self.fixture()
        target = np.eye(4)
        target[:3, 3] = [.5, .2, -.2]
        for whole in (True, False):
            command = c.command(st, target, whole)
            self.assertEqual(command.status, 'solved')
            u = command.velocity
            self.assertLessEqual(np.linalg.norm(u[:2]), .25+1e-7)
            self.assertLessEqual(np.max(np.abs(u[3:])), .5+1e-7)
            self.assertLessEqual(np.max(np.abs(c.runtime.drive.kin.inverse(u[:3]))), 12.+1e-7)
            if not whole:
                np.testing.assert_allclose(u[:3], 0.)

    def test_extra_infeasible(self):
        c, st = self.fixture()
        A = np.zeros((1, 9)); A[0, 0] = 1.
        cmd = c.command(st, np.eye(4), extra=LinearConstraints(A, np.array([1.]), np.array([np.inf])))
        self.assertIsNone(cmd.velocity)

    def test_reference_substeps(self):
        c, st = self.fixture()
        target = np.eye(4); target[2, 3] = -.2
        cmd = c.command(st, target, False)
        commands = []
        c.runtime.step = lambda u, q, dq: commands.append((u.copy(), q.copy(), dq.copy()))
        for elapsed in (.0005, .01, .02):
            c.execute_substep(cmd, elapsed)
        np.testing.assert_allclose(commands[-1][1][:6], cmd.q_start[:6]+.02*cmd.velocity[3:])
        np.testing.assert_allclose(commands[-1][2][:6], cmd.velocity[3:])
        np.testing.assert_allclose(c.q_ref, commands[-1][1])

    def test_json_numpy(self):
        self.assertEqual(json.loads(json.dumps({'flag': np.bool_(True), 'values': np.array([1, 2])}, default=json_default)), {'flag': True, 'values': [1, 2]})

    def test_bad_settings(self):
        with self.assertRaises(ValueError): CartesianSettings(max_arm_speed=2.)
        with self.assertRaises(ValueError): CartesianSettings(dt=0.)


if __name__ == '__main__': unittest.main()
